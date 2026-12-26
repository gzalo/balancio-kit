"""Read the runs stored on the robot, and write them for fit_robot.cpp.

  python tools/read_runs.py read <port> runs.json     needs pyserial; restarts the robot, motors off
  python tools/read_runs.py export runs.json runs.txt [run ...]     needs numpy

fit_robot.cpp reads one row per 10 ms: lean [rad], lean rate [rad/s], mean duty, forward accel [g].
"""

import json
import re
import sys
import time


def read(port: str, out: str) -> None:
    import serial

    link = serial.Serial()
    link.port, link.baudrate, link.timeout, link.dtr, link.rts = port, 115200, 1, False, False
    link.open()
    deadline = time.time() + 15
    while b"Pitch estimate" not in link.readline():
        if time.time() > deadline:
            sys.exit("The robot sent no pitch estimate.")
    link.write(b"D")
    runs, deadline = [], time.time() + 300
    while time.time() < deadline:
        line = link.readline().decode(errors="replace").strip()
        if "LOG end" in line:
            json.dump(runs, open(out, "w"))
            return
        header = re.search(r"LOG run=(\d+) drive=(-?\d+) travelled=(\S+) heading=(\S+) bytes=(\d+)", line)
        if not header:
            continue
        link.timeout = 10
        data = link.read(int(header[5]))
        link.timeout = 1
        if len(data) != int(header[5]):
            sys.exit(f"Run {header[1]} is incomplete.")
        print(f"run {header[1]}: {len(data) / 1200:.0f} s")
        runs.append({"run": int(header[1]), "drive": int(header[2]), "data": data.hex()})
    sys.exit("The robot didn't finish sending.")


def export(source: str, out: str, wanted: list[int]) -> None:
    import numpy as np

    def smooth(x, sigma):
        k = np.arange(-4 * sigma, 4 * sigma + 1)
        w = np.exp(-0.5 * (k / sigma) ** 2)
        return np.convolve(x, w, "same") / np.convolve(np.ones(len(x)), w, "same")

    runs = [r for r in json.load(open(source)) if not wanted or r["run"] in wanted]
    with open(out, "w") as f:
        f.write(f"{len(runs)}\n")
        for run in runs:
            v = np.frombuffer(bytes.fromhex(run["data"]), "<i2").reshape(-1, 6).astype(float)
            rate, up, forward = np.radians(v[:, 0] / 16.4), v[:, 2] / 16384, v[:, 3] / 16384
            rate = rate - rate[100:-100].mean()
            # The gyro gives the fast part of the lean and the accelerometer the slow part, without lag.
            turned = np.cumsum(rate) * 0.01
            lean = turned + smooth(np.arctan2(-forward, up) - turned, 200)
            duty = -(v[:, 4] + v[:, 5]) / 2 / 255
            keep = slice(100, -100)
            f.write(f"{len(lean[keep])}\n")
            np.savetxt(f, np.c_[lean, rate, duty, forward][keep], fmt="%.6g")


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "read":
        read(*sys.argv[2:])
    elif len(sys.argv) >= 4 and sys.argv[1] == "export":
        export(sys.argv[2], sys.argv[3], [int(a) for a in sys.argv[4:]])
    else:
        sys.exit(__doc__)
