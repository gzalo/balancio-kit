"""Watch or tune the Balancio pitch controller over BLE."""

import argparse
import asyncio
import math
import struct
import sys
from collections import deque
from contextlib import suppress
from statistics import mean
from typing import NamedTuple

from bleak import BleakClient
from bleak.exc import BleakError

DEVICE_ADDRESS = "C8:2E:18:52:04:6A"
TUNE_UUID = "12345678-1234-1234-1234-1234567890ac"
ACK = struct.Struct("<cBBBfff")
TELEMETRY = struct.Struct("<cBffI")
GAINS = struct.Struct("<fff")
ENABLED, IMU_READY, TUNING, PULSE = 1, 2, 4, 8
OK, NOT_READY, INVALID, INACTIVE, SAVE_FAILED = range(5)


class TuneError(RuntimeError):
    pass


class TrialInterrupted(TuneError):
    """The operator can re-arm the robot and resume the automatic search."""


class Sample(NamedTuple):
    flags: int
    error: float
    pwm: float
    ms: int


class Evaluation(NamedTuple):
    score: float
    recovery_rms: float
    peak: float
    settled: bool
    moved: bool


class Robot:
    def __init__(self, client):
        self.client = client
        self.next_id = 0
        self.responses = {}
        self.samples = asyncio.Queue(maxsize=160)
        self.history = deque(maxlen=200)
        self.write_lock = asyncio.Lock()
        self.stop = asyncio.Event()
        self.tuning = False

    def notification(self, _characteristic, data):
        if data[:1] == b"A" and len(data) == ACK.size:
            _, request_id, status, flags, kp, ki, kd = ACK.unpack(data)
            pending = self.responses.get(request_id)
            if pending and not pending.done():
                pending.set_result((status, flags, (kp, ki, kd)))
        elif data[:1] == b"T" and len(data) == TELEMETRY.size:
            _, *fields = TELEMETRY.unpack(data)
            sample = Sample(*fields)
            self.history.append(sample)
            if self.samples.full():
                self.samples.get_nowait()
            self.samples.put_nowait(sample)

    async def write(self, payload):
        async with self.write_lock:
            await asyncio.wait_for(self.client.write_gatt_char(TUNE_UUID, payload, response=True), 1.0)

    async def request(self, opcode, gains=None):
        self.next_id = (self.next_id + 1) % 256
        request_id = self.next_id
        result = asyncio.get_running_loop().create_future()
        self.responses[request_id] = result
        try:
            payload = opcode.encode("ascii") + bytes((request_id,))
            if gains is not None:
                payload += GAINS.pack(*gains)
            await self.write(payload)
            return await asyncio.wait_for(result, 2.0)
        except asyncio.TimeoutError as exc:
            raise TuneError(f"Timed out waiting for the robot's BLE reply to {opcode}.") from exc
        finally:
            self.responses.pop(request_id, None)

    async def command(self, opcode, gains=None):
        status, flags, applied = await self.request(opcode, gains)
        if status == OK:
            return flags, applied
        if status in (NOT_READY, INACTIVE):
            if not flags & IMU_READY:
                raise TuneError("The robot stopped reporting valid IMU readings. Check its serial log.")
            raise TrialInterrupted("The robot stopped tuning or moved outside the upright range.")
        reason = {
            INVALID: "Robot rejected the pitch gains or command.",
            SAVE_FAILED: "Flash storage failed. The robot restored its previous gains.",
        }
        raise TuneError(reason.get(status, f"Unexpected tuning status {status}."))

    async def heartbeat(self, finished):
        while not finished.is_set():
            if self.tuning:
                await self.write(b"H\x00")
            with suppress(asyncio.TimeoutError):
                await asyncio.wait_for(finished.wait(), 0.3)

    async def start_tuning(self, *, timeout=30):
        clock = asyncio.get_running_loop().time
        deadline = math.inf if timeout is None else clock() + timeout
        wait = "Ctrl+C cancels." if timeout is None else f"Waiting up to {timeout} seconds."
        print(f"Set the robot upright, then press its hardware enable button. {wait}", flush=True)
        while clock() < deadline and not self.stop.is_set():
            status, _, gains = await self.request("B")
            if status == OK:
                self.tuning = True
                return gains
            if status != NOT_READY:
                raise TuneError(f"Unable to start tuning (status {status}).")
            await asyncio.sleep(0.35)
        raise TuneError("Tuning canceled." if self.stop.is_set() else "The robot did not enter tuning mode.")

    async def resume_tuning(self, interruption):
        print(f"Tuning paused. {interruption}", flush=True)
        self.tuning = False
        # Stop an active trial if the desktop's tilt limit tripped first.
        status, _, _ = await self.request("X")
        if status not in (OK, INACTIVE):
            raise TuneError(f"Unable to stop the interrupted trial (status {status}).")
        await self.start_tuning(timeout=None)
        print("Robot ready. Resuming automatic tuning.", flush=True)

    async def collect(self, duration, heartbeat):
        # Discard samples sent before the latest command took effect.
        while not self.samples.empty():
            self.samples.get_nowait()
        samples = []
        started = asyncio.get_running_loop().time()
        while asyncio.get_running_loop().time() - started < duration + 1.5:
            if self.stop.is_set():
                raise TuneError("Tuning canceled.")
            if heartbeat.done():
                heartbeat.result()
            try:
                sample = await asyncio.wait_for(self.samples.get(), 0.8)
            except asyncio.TimeoutError as exc:
                raise TuneError("No tuning telemetry received from the robot. Check BLE and the serial log.") from exc
            if not sample.flags & IMU_READY or not math.isfinite(sample.error) or not math.isfinite(sample.pwm):
                raise TuneError("The robot stopped reporting valid IMU readings. Check its serial log.")
            if abs(sample.error) > 0.24:
                raise TrialInterrupted("The robot tilted too far during the trial.")
            if sample.flags & (ENABLED | TUNING) != (ENABLED | TUNING):
                raise TrialInterrupted("The robot stopped the trial and disabled its motors.")
            if samples:
                gap = elapsed_ms(sample, samples[-1])
                if gap == 0:
                    continue
                if gap > 250:
                    raise TuneError("BLE telemetry is too sparse for a comparable trial.")
            samples.append(sample)
            if elapsed_ms(sample, samples[0]) >= duration * 1000:
                if len(samples) < duration * 15:
                    raise TuneError("Too few telemetry samples to score the trial.")
                return samples
        raise TuneError("Timed out collecting a pitch trial.")


def elapsed_ms(newer, older):
    return (newer.ms - older.ms) & 0xFFFFFFFF


def rms(values):
    return math.sqrt(mean(value * value for value in values))


def score_trial(samples):
    pulse_errors = []
    recovery = []
    for sample in samples:
        if sample.flags & PULSE:
            pulse_errors.append(sample.error)
            recovery.clear()
        elif pulse_errors:
            recovery.append(sample)
    if len(recovery) < 30 or elapsed_ms(recovery[-1], recovery[0]) < 1900:
        raise TuneError("The measurement did not include the full return to upright.")

    peak = max(abs(sample.error) for sample in samples)
    tail = [sample.error for sample in recovery if elapsed_ms(recovery[-1], sample) <= 800]
    tail_rms = rms(tail)
    recovery_rms = rms(sample.error for sample in recovery)
    effort = rms(sample.pwm / 255 for sample in samples)
    score = recovery_rms + 0.25 * peak + 0.035 * effort
    moved = max(pulse_errors) - min(pulse_errors) >= 0.005
    return Evaluation(score, recovery_rms, peak, tail_rms <= 0.07 and peak <= 0.18, moved)


def describe_gains(gains):
    return " ".join(f"{name}={value:.3f}" for name, value in zip(("P", "I", "D"), gains))


async def evaluate(robot, gains, heartbeat, label):
    print(f"{label}  {describe_gains(gains)}", flush=True)
    await robot.command("G", gains)
    await robot.collect(0.9, heartbeat)
    await robot.command("E")
    result = score_trial(await robot.collect(4.0, heartbeat))
    if not result.moved:
        print("  Too little measured response to judge this trial.", flush=True)
    state = "settled" if result.settled else "did not settle"
    print(f"  Return RMS {math.degrees(result.recovery_rms):.2f} deg, "
          f"peak {math.degrees(result.peak):.2f} deg, {state}.", flush=True)
    return result


def neighbors(gains, starting, axis, step):
    lower = (0.01, 0.0, 0.0)
    upper = (5000.0, 50000.0, 100.0)
    scale = max(starting[axis], (1.0, 500.0, 1.0)[axis])
    low = max(lower[axis], starting[axis] - 0.30 * scale)
    high = min(upper[axis], starting[axis] + 0.30 * scale)
    for direction in (-1, 1):
        candidate = list(gains)
        candidate[axis] = min(high, max(low, gains[axis] + direction * step * scale))
        if not math.isclose(candidate[axis], gains[axis]):
            yield GAINS.unpack(GAINS.pack(*candidate))


async def autotune(robot, initial, heartbeat, finish):
    while True:
        try:
            baseline = await evaluate(robot, initial, heartbeat, "Baseline")
            break
        except TrialInterrupted as exc:
            await robot.resume_tuning(exc)
    if not baseline.moved:
        raise TuneError("The robot did not respond to the test pulse. Let it balance freely on its wheels.")
    verified = {initial: baseline.score} if baseline.settled else {}
    rejected = set()
    best = initial
    for step in (0.15, 0.07):
        for axis in range(3):
            for candidate in neighbors(best, initial, axis, step):
                if candidate in rejected:
                    continue
                try:
                    result = await evaluate(robot, candidate, heartbeat, "Candidate")
                    if result.moved and result.settled:
                        best_score = verified.get(best, math.inf)
                        verified[candidate] = min(result.score, verified.get(candidate, math.inf))
                        if result.score < best_score * 0.95:
                            best = candidate
                    await robot.command("G", best)
                except TrialInterrupted as exc:
                    rejected.add(candidate)
                    verified.pop(candidate, None)
                    if best not in verified:
                        best = min(verified, key=verified.get) if verified else initial
                    print(f"Skipping interrupted candidate  {describe_gains(candidate)}", flush=True)
                    await robot.resume_tuning(exc)

    # Confirm the selected gains again. If they trip a cutoff, try the next measured set.
    finalists = sorted(verified, key=lambda gains: (gains != best, verified[gains]))
    for i, candidate in enumerate(finalists):
        try:
            confirmation = await evaluate(robot, candidate, heartbeat, "Confirmation")
            reference = baseline.score if baseline.settled else verified[candidate]
            if (confirmation.moved and confirmation.settled and
                    confirmation.score <= max(reference * 1.2, reference + 0.01)):
                if robot.stop.is_set():
                    raise TuneError("Tuning canceled.")
                return await robot.command(finish)
        except TrialInterrupted as exc:
            if i + 1 == len(finalists):
                raise TuneError(f"{exc} No other verified gain set is available to confirm.") from exc
            await robot.resume_tuning(exc)
    raise TuneError("No tested gain set reproduced a stable result.")


async def watch(robot):
    _, gains = await robot.command("R")
    print(f"Current pitch gains  {describe_gains(gains)}")
    while not robot.stop.is_set():
        sample = await asyncio.wait_for(robot.samples.get(), 2.0)
        if sample.flags & IMU_READY:
            mode = "enabled" if sample.flags & ENABLED else "disabled"
            print(f"Pitch error {math.degrees(sample.error):+6.2f} deg, PWM {sample.pwm:+4.0f}, {mode}", flush=True)
        await asyncio.sleep(0.15)
        while not robot.samples.empty():
            robot.samples.get_nowait()


async def show_plot(robot, pygame):
    pygame.init()
    try:
        screen = pygame.display.set_mode((620, 320))
        pygame.display.set_caption("Balancio pitch tuning")
        font = pygame.font.Font(None, 24)
        while not robot.stop.is_set():
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    robot.stop.set()
            screen.fill((24, 27, 31))
            samples = list(robot.history)
            for y, values, scale, label, color in (
                (20, [math.degrees(s.error) for s in samples], 20, "Pitch error (deg)", (115, 223, 159)),
                (165, [s.pwm for s in samples], 255, "Motor command (PWM)", (118, 174, 250)),
            ):
                current = f"{values[-1]:+.2f}" if values else "waiting for telemetry"
                screen.blit(font.render(f"{label}   {current}", True, color), (20, y))
                mid = y + 76
                pygame.draw.line(screen, (78, 83, 91), (20, mid), (600, mid))
                points = [(20 + i * 580 / max(1, len(values) - 1),
                           mid - 48 * max(-1, min(1, value / scale)))
                          for i, value in enumerate(values) if math.isfinite(value)]
                if len(points) > 1:
                    pygame.draw.lines(screen, color, False, points, 2)
            pygame.display.flip()
            await asyncio.sleep(1 / 30)
    finally:
        pygame.quit()


async def tune(robot, args):
    # Include BEGIN in cleanup in case the robot receives it and the response is lost.
    completed = False
    heartbeat = None
    finished = asyncio.Event()
    try:
        initial = await robot.start_tuning()
        heartbeat = asyncio.create_task(robot.heartbeat(finished))
        finish = "S" if args.save else "K"
        if args.gains is None:
            _, applied = await autotune(robot, initial, heartbeat, finish)
        else:
            result = await evaluate(robot, tuple(args.gains), heartbeat, "Manual gains")
            if not result.moved or not result.settled:
                raise TuneError("The requested gains did not keep the robot upright. Restoring the previous gains.")
            if robot.stop.is_set():
                raise TuneError("Tuning canceled.")
            _, applied = await robot.command(finish)
        completed = True
        scope = "saved to flash" if args.save else "active until reset"
        print(f"{describe_gains(applied)}  ({scope}). Motors disabled.")
    finally:
        finished.set()
        if heartbeat is not None:
            await asyncio.gather(heartbeat, return_exceptions=True)
        if not completed and robot.client.is_connected:
            with suppress(BleakError, asyncio.TimeoutError, TuneError):
                await robot.command("X")


async def run(args):
    pygame = None
    if args.plot:
        try:
            import pygame
        except ImportError as exc:
            raise TuneError("Install pygame to use --plot.") from exc
    async with BleakClient(args.address, winrt={"use_cached_services": False}) as client:
        robot = Robot(client)
        await client.start_notify(TUNE_UUID, robot.notification)
        plot = asyncio.create_task(show_plot(robot, pygame)) if pygame is not None else None
        try:
            if args.watch:
                await watch(robot)
            else:
                await tune(robot, args)
        finally:
            robot.stop.set()
            if plot is not None:
                await plot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address", default=DEVICE_ADDRESS, help="BLE address or platform device ID")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--gains", nargs=3, type=float, metavar=("KP", "KI", "KD"), help="test specific gains")
    mode.add_argument("--watch", action="store_true", help="watch telemetry without writing gains")
    parser.add_argument("--save", action="store_true", help="save verified gains on the ESP32")
    parser.add_argument("--plot", action="store_true", help="show live pitch and PWM graphs with pygame")
    args = parser.parse_args()
    if args.watch and args.save:
        parser.error("--watch cannot save gains")
    if args.gains is not None:
        kp, ki, kd = args.gains
        if not (0 < kp <= 5000 and 0 <= ki <= 50000 and 0 <= kd <= 100):
            parser.error("use 0 < KP <= 5000, 0 <= KI <= 50000, and 0 <= KD <= 100")
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        return 130
    except (BleakError, asyncio.TimeoutError, TuneError) as exc:
        reason = str(exc).strip() or (
            "Timed out waiting for the robot." if isinstance(exc, asyncio.TimeoutError)
            else f"{type(exc).__name__}. Check the robot's BLE connection.")
        print(f"PID tuner stopped. {reason}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
