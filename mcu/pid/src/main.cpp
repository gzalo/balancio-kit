#include <Arduino.h>
#include <PID_v1.h>
#include <Preferences.h>
#include <cmath>

#include "balance.h"
#include "ble.h"
#include "config.h"
#include "dc_motor.h"
#include "imu.h"
#include "run_log.h"
#include "state.h"
#include "timer.h"

namespace {
constexpr ImuOffsets kDefaultOffsets{{X_ACCEL_OFFSET, Y_ACCEL_OFFSET, Z_ACCEL_OFFSET},
                                     {X_GYRO_OFFSET, Y_GYRO_OFFSET, Z_GYRO_OFFSET}};
constexpr PitchGains kDefaultGains{KP_PITCH, KI_PITCH, KD_PITCH};
constexpr Target kNeutralTarget{kUprightPitch, 0.0f};
constexpr uint32_t kImuTimeoutMs = 100;
constexpr uint32_t kTuningTimeoutMs = 1500;
constexpr uint32_t kPulseHalfMs = 600;
constexpr float kPulsePitch = 0.035f;
constexpr float kTuningStartLimit = 0.15f;
constexpr float kTuningStopLimit = 0.30f;

struct TuneSession {
  bool active = false;
  bool pulsing = false;
  uint32_t connection = 0;
  uint32_t heartbeat = 0;
  uint32_t pulseStart = 0;
  uint32_t saturatedSince = 0;
  PitchGains previous{};
};

State state;
Imu imu;
Motors motors;
Preferences storage;
TuneSession tune;
ImuOffsets imuOffsets = kDefaultOffsets;
PitchGains gains = kDefaultGains;
Target target = kNeutralTarget;
bool enabled = false;
bool imuReady = false;
bool hasSample = false;
bool storageReady = false;
bool stateFeedback = true; // Balance with BalanceController instead of the PID
BalanceController balance;
bool predictive = false; // BalanceController decides the duties with the MPC instead of the LQR
Mpc mpc;
uint32_t slowestStep = 0; // In this run [us]
RunLog runLog;
// Done once, 8 s after enabling
enum class Route { kNone, kLine, kSquare } route = Route::kNone;
constexpr float kLineLength = 1.0f, kSquareSide = 0.5f; // [m]
bool logging = false; // Send every IMU sample and motor duty, for replay through the EKF
uint32_t sampleMs = 0;

double pitchInput = 0;
double pitchOutput = 0;
double pitchSetpoint = kUprightPitch;
PID pitchControl(&pitchInput, &pitchOutput, &pitchSetpoint, KP_PITCH, KI_PITCH, KD_PITCH, DIRECT);

bool validGains(const PitchGains &candidate) {
  return std::isfinite(candidate.kp) && candidate.kp > 0 && candidate.kp <= 5000 &&
         std::isfinite(candidate.ki) && candidate.ki >= 0 && candidate.ki <= 50000 &&
         std::isfinite(candidate.kd) && candidate.kd >= 0 && candidate.kd <= 100;
}

void applyGains(const PitchGains &candidate) {
  gains = candidate;
  pitchControl.SetTunings(gains.kp, gains.ki, gains.kd);
}

void stopMotors() {
  motors.stop();
  pitchControl.SetMode(MANUAL);
  pitchOutput = 0;
}

bool imuFresh(uint32_t now) {
  return imuReady && hasSample && now - sampleMs <= kImuTimeoutMs;
}

uint8_t tuningFlags(uint32_t now) {
  uint8_t flags = 0;
  if (enabled) flags |= tuneEnabled;
  if (imuFresh(now)) flags |= tuneImuReady;
  if (tune.active) flags |= tuneActive;
  if (tune.pulsing) flags |= tunePulse;
  return flags;
}

float pitchError() { return state.pitch - kUprightPitch; }

void endTune() {
  tune = {};
  enabled = false;
  stopMotors();
  pitchSetpoint = kUprightPitch;
  target = kNeutralTarget;
  bleClearTarget();
}

void abortTune(const char *reason, uint32_t now) {
  applyGains(tune.previous);
  endTune();
  Serial.println(reason);
  bleTuneTelemetry(tuningFlags(now), pitchError(), 0, sampleMs);
}

void checkTune(uint32_t now) {
  if (!tune.active) {
    return;
  }
  if (!enabled || !imuFresh(now) || std::abs(pitchError()) > kTuningStopLimit ||
      !bleConnected() || tune.connection != bleConnection() ||
      now - tune.heartbeat >= kTuningTimeoutMs) {
    abortTune("PID tuning stopped. Previous gains restored and motors disabled.", now);
  } else if (tune.pulsing && now - tune.pulseStart >= 2 * kPulseHalfMs) {
    tune.pulsing = false;
  }
}

TuneResult handleTune(const TuneCommand &command, uint32_t now) {
  if (command.opcode == 'R') {
    return TuneResult::ok;
  }
  if (command.opcode == 'B') {
    if (stateFeedback || tune.active || !enabled || !imuFresh(now) || std::abs(pitchError()) > kTuningStartLimit) {
      return TuneResult::notReady;
    }
    tune.active = true;
    tune.connection = command.connection;
    tune.heartbeat = now;
    tune.previous = gains;
    target = kNeutralTarget;
    bleClearTarget();
    Serial.println("Pitch PID tuning started.");
    return TuneResult::ok;
  }
  if (!tune.active || tune.connection != command.connection) {
    return TuneResult::inactive;
  }
  if (command.opcode == 'X') {
    abortTune("PID tuning canceled. Previous gains restored and motors disabled.", now);
    return TuneResult::ok;
  }
  if (tune.pulsing) {
    return TuneResult::notReady;
  }
  switch (command.opcode) {
    case 'G':
      if (!validGains(command.gains)) {
        return TuneResult::invalid;
      }
      applyGains(command.gains);
      return TuneResult::ok;
    case 'E':
      if (std::abs(pitchError()) > kTuningStartLimit) {
        return TuneResult::notReady;
      }
      tune.pulsing = true;
      tune.pulseStart = now;
      return TuneResult::ok;
    case 'K':
    case 'S': {
      if (std::abs(pitchError()) > kTuningStartLimit) {
        return TuneResult::notReady;
      }
      const PitchGains previous = tune.previous;
      endTune(); // Flash writes run with motor outputs stopped.
      if (command.opcode == 'S' &&
          (!storageReady || storage.putBytes("pitch-pid", &gains, sizeof(gains)) != sizeof(gains))) {
        applyGains(previous);
        Serial.println("PID save failed. Previous gains restored.");
        return TuneResult::saveFailed;
      }
      Serial.printf("PID tuning complete. P %.3f I %.3f D %.3f\n", gains.kp, gains.ki, gains.kd);
      return TuneResult::ok;
    }
    default:
      return TuneResult::invalid;
  }
}

void serviceBle(uint32_t now) {
  static uint32_t lastConnection = 0;
  if (lastConnection != bleConnection()) {
    lastConnection = bleConnection();
    target = kNeutralTarget;
  }

  TuneCommand command;
  while (bleReadTuneCommand(command)) {
    if (!bleConnected() || command.connection != bleConnection()) {
      continue;
    }
    if (command.opcode == 'H') {
      if (tune.active && tune.connection == command.connection) {
        tune.heartbeat = now;
      }
    } else {
      const TuneResult result = handleTune(command, now);
      bleTuneReply(command, result, tuningFlags(now), gains);
    }
  }
  if (!tune.active && bleConnected()) {
    bleReadTarget(target);
  }
}

void checkLeds() {
  constexpr uint8_t pins[]{PIN_LEDR, PIN_LEDG, PIN_LEDB};
  for (const uint8_t pin : pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  for (int pass = 0; pass < 2; ++pass) {
    for (const uint8_t pin : pins) {
      digitalWrite(pin, HIGH);
      delay(70);
      digitalWrite(pin, LOW);
    }
  }
}

// A press stops the motors at once, or starts them on release. Held for a second, until the green LED
// lights, it starts an MPC run of the square instead, with no need for a serial cable.
void handleEnableButton(uint32_t now, bool reset = false) {
  constexpr uint32_t kHoldMs = 1000;
  static bool starting = false, held = false, chosenByHold = false;
  static int stable = digitalRead(PIN_ENABLE_BUTTON);
  static int lastRead = stable;
  static uint32_t changedAt = now;
  const int reading = digitalRead(PIN_ENABLE_BUTTON);
  if (reset) {
    stable = lastRead = reading;
    changedAt = now;
    starting = held = false;
    digitalWrite(PIN_LEDG, LOW);
    return;
  }
  if (reading != lastRead) {
    lastRead = reading;
    changedAt = now;
  }
  if (reading != stable && now - changedAt >= 40) {
    stable = reading;
    if (stable == LOW) {
      starting = !enabled;
      enabled = false;
    } else if (starting) {
      if (held || chosenByHold) {
        predictive = held;
        route = held ? Route::kSquare : Route::kNone;
      }
      chosenByHold = held;
      enabled = imuFresh(now);
      starting = held = false;
      digitalWrite(PIN_LEDG, LOW);
    }
  }
  if (starting && !held && stateFeedback && stable == LOW && now - changedAt >= kHoldMs) {
    held = true;
    digitalWrite(PIN_LEDG, HIGH);
  }
}

void runImuCalibration() {
  if (enabled || tune.active || !imuReady) {
    Serial.println("Stop the motors with the enable button and check the IMU before calibrating.");
    return;
  }
  stopMotors();
  ImuOffsets candidate;
  if (imu.calibrate(candidate) && imu.startDmp(candidate)) {
    imuOffsets = candidate;
    if (storageReady && storage.putBytes("imu-offsets", &imuOffsets, sizeof(imuOffsets)) == sizeof(imuOffsets)) {
      Serial.println("IMU offsets saved on the ESP32.");
    } else {
      Serial.println("IMU offsets are active until reset. Flash storage write failed.");
    }
  } else {
    imuReady = imu.startDmp(imuOffsets);
    if (imuReady) {
      Serial.println("Previous IMU offsets restored.");
    }
  }
  hasSample = false;
  target = kNeutralTarget;
  bleClearTarget();
  handleEnableButton(millis(), true);
}

// Temporary: motor identification with the wheels off the ground. At each duty it sends battery
// voltage and 1 s of raw accelerometer samples; motor speed is the vibration frequency.
// countTurns: 20 s of the left motor at one slow duty, to count wheel turns by eye.
void runMotorTest(bool countTurns) {
  if (enabled || tune.active || !imuReady) {
    Serial.println("Disable the motors and check the IMU before the motor test.");
    return;
  }
  constexpr int duties[] = {0, 15, 25, 35, 45, 60, 80, 100, 130, 170, 210, 255};
  constexpr int kSamples = 1000;
  static int16_t samples[kSamples][3];
  while (Serial.available()) Serial.read();
  Serial.println("Motor test: starts in 3 s. Any key or the enable button stops it.");
  imu.startRaw();
  bool aborted = false;
  const auto stopRequested = [&] {
    aborted = aborted || Serial.available() || digitalRead(PIN_ENABLE_BUTTON) == LOW;
    return aborted;
  };
  const auto hold = [&](uint32_t duration) {
    const uint32_t start = millis();
    while (!stopRequested() && millis() - start < duration) delay(2);
  };
  hold(3000);
  for (int run = 0; run < (countTurns ? 1 : 4) && !aborted; ++run) {
    const bool leftWheel = run < 2;
    const int sign = run % 2 ? -1 : 1;
    for (const int duty : duties) {
      if (countTurns && duty != 60) continue;
      const int pwm = sign * duty;
      motors.drive(leftWheel ? pwm : 0, leftWheel ? 0 : pwm, millis(), false);
      hold(countTurns ? 9000 : 500);
      uint32_t millivolts = 0;
      const uint32_t start = micros();
      for (int i = 0; i < kSamples && !stopRequested(); ++i) {
        while (micros() - start < i * 1000u) {}
        imu.readRawAccel(samples[i]);
        if (i % 50 == 0) millivolts += analogReadMilliVolts(PIN_BATTERY_SENSE);
      }
      const uint32_t elapsed = micros() - start;
      if (aborted) break;
      Serial.printf("CAP wheel=%c pwm=%d battery=%.3f us=%lu bytes=%u\n", leftWheel ? 'L' : 'R', pwm,
                    millivolts / 20 * 133.0f / 33.0f / 1000.0f, static_cast<unsigned long>(elapsed),
                    static_cast<unsigned>(sizeof(samples)));
      Serial.write(reinterpret_cast<const uint8_t *>(samples), sizeof(samples));
      Serial.println();
      if (countTurns) {
        Serial.flush();
        while (!stopRequested() && micros() - start < 11000000u) delay(1);
      }
    }
    motors.stop();
    hold(1000);
  }
  motors.stop();
  Serial.println(aborted ? "Motor test stopped." : "Motor test done.");
  while (Serial.available()) Serial.read();
  imuReady = imu.startDmp(imuOffsets);
  hasSample = false;
  handleEnableButton(millis(), true);
}

void updateStateFeedback(uint32_t now, bool freshReading) {
  static bool running = false;
  static uint32_t startedAt = 0;
  static bool driven = false;
  if (!freshReading && imuFresh(now)) return; // Keep the last duty.
  if (freshReading) {
    const float gyro = imu.rawGyro()[0] / 16.4f * DEG_TO_RAD;
    const float yawGyro = imu.rawGyro()[1] / 16.4f * DEG_TO_RAD;
    balance.sense(gyro, yawGyro, imu.rawAccel()[1] / 16384.0f, imu.rawAccel()[2] / 16384.0f, !enabled);
  }
  const float limit = running ? BalanceController::kFallLean : BalanceController::kStartLean;
  if (stateFeedback && enabled && std::abs(balance.lean()) > limit) {
    enabled = false; // Stays off until the button is pressed again.
  }
  if (!stateFeedback || !enabled) {
    if (stateFeedback) stopMotors();
    if (running) {
      Serial.printf("RUN travelled=%.3f m heading=%.1f deg slowest step=%u us\n", balance.travelled(),
                    balance.heading() * RAD_TO_DEG, slowestStep);
      digitalWrite(PIN_LEDB, HIGH);
      runLog.save(balance.travelled(), balance.heading());
      digitalWrite(PIN_LEDB, LOW);
      hasSample = false; // The IMU queue overflowed meanwhile.
      handleEnableButton(millis(), true);
    }
    running = false;
    return;
  }
  if (!running) {
    balance.reset(predictive);
    mpc.reset();
    slowestStep = 0;
    running = true;
    driven = false;
    startedAt = now;
    runLog.start();
  }
  if (route != Route::kNone && !driven && now - startedAt >= 8000) {
    driven = true;
    Serial.printf("DRIVE from travelled=%.3f\n", balance.travelled());
    if (route == Route::kSquare) {
      balance.square(kSquareSide);
    } else {
      balance.drive(kLineLength);
    }
    runLog.markDrive();
  }
  // The firmware's left motor is the right wheel seen from behind, and its forward is backward.
  const uint32_t stepStart = micros();
  const auto duty = balance.step(predictive ? &mpc : nullptr);
  slowestStep = std::max<uint32_t>(slowestStep, micros() - stepStart);
  const int left = -static_cast<int>(std::lround(duty.right * 255));
  const int right = -static_cast<int>(std::lround(duty.left * 255));
  pitchOutput = (left + right) / 2;
  motors.drive(left, right, now, false);
  const auto &g = imu.rawGyro();
  const auto &a = imu.rawAccel();
  runLog.add({{g[0], g[1]}, {a[1], a[2]}, {static_cast<int16_t>(left), static_cast<int16_t>(right)}});
}

// The motors must be disabled: this only times the controller, and the next run resets it.
void switchPredictive() {
  predictive = !predictive;
  balance.reset(predictive);
  mpc.reset();
  uint32_t total = 0, slowest = 0;
  for (int i = 0; i < 20; ++i) {
    const uint32_t start = micros();
    balance.step(predictive ? &mpc : nullptr);
    const uint32_t took = micros() - start;
    total += took;
    slowest = std::max(slowest, took);
  }
  Serial.printf("State feedback with the %s: %u us per step, slowest %u us.\n", predictive ? "MPC" : "LQR",
                total / 20, slowest);
}

void updateMotors(uint32_t now, bool freshReading) {
  if (!enabled || !imuFresh(now) || !state.isPitchWithinRange()) {
    stopMotors();
    return;
  }
  if (!freshReading) {
    motors.refresh(now);
    return;
  }

  pitchInput = state.pitch;
  pitchSetpoint = tune.active ? kUprightPitch : target.pitch;
  if (tune.pulsing) {
    pitchSetpoint += now - tune.pulseStart < kPulseHalfMs ? kPulsePitch : -kPulsePitch;
  }
  pitchControl.SetMode(AUTOMATIC);
  pitchControl.Compute();

  if (tune.active && std::abs(pitchOutput) >= 254) {
    if (tune.saturatedSince == 0) {
      tune.saturatedSince = now;
    } else if (now - tune.saturatedSince >= 350) {
      abortTune("PID tuning stopped after sustained PWM saturation.", now);
      return;
    }
  } else {
    tune.saturatedSince = 0;
  }

  const int turn = tune.active ? 0 : static_cast<int>(target.yaw);
  motors.drive(pitchOutput - turn, pitchOutput + turn, now, turn == 0);
}

void report(uint32_t now, bool freshReading) {
  static uint32_t lastTelemetry = 0;
  static uint32_t lastSerial = 0;
  if (freshReading && now - lastTelemetry >= 40) {
    lastTelemetry = now;
    const float motorPwm = (motors.leftOutput().pwm + motors.rightOutput().pwm) / 2.0f;
    bleTuneTelemetry(tuningFlags(now), pitchError(), motorPwm, sampleMs);
  }
  if (freshReading && logging) {
    const auto &q = imu.rawQuaternion();
    const auto &g = imu.rawGyro();
    const auto &a = imu.rawAccel();
    Serial.printf("I,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", static_cast<unsigned long>(now), q[0], q[1],
                  q[2], q[3], g[0], g[1], g[2], motors.leftOutput().pwm, motors.rightOutput().pwm, a[0],
                  a[1], a[2]);
  } else if (freshReading && now - lastSerial >= 100) {
    lastSerial = now;
    const auto left = motors.leftOutput();
    const auto right = motors.rightOutput();
    Serial.printf("Pitch estimate: %.4f rad (%.2f deg), target %.4f, PWM req/L/R %.0f/%d/%d, flips L/R %lu/%lu, t=%lu\n",
                  state.pitch, state.pitch * RAD_TO_DEG, pitchSetpoint, pitchOutput,
                  left.pwm, right.pwm, static_cast<unsigned long>(left.reversals),
                  static_cast<unsigned long>(right.reversals), static_cast<unsigned long>(now));
  }
}
} // namespace

void setup() {
  Serial.begin(115200, SERIAL_8N1);
  pinMode(PIN_ENABLE_BUTTON, INPUT_PULLUP);
  motors.init();
  checkLeds();

  storageReady = storage.begin("balancio", false);
  if (storageReady) {
    ImuOffsets savedOffsets;
    PitchGains savedGains;
    if (storage.getBytesLength("imu-offsets") == sizeof(savedOffsets) &&
        storage.getBytes("imu-offsets", &savedOffsets, sizeof(savedOffsets)) == sizeof(savedOffsets)) {
      imuOffsets = savedOffsets;
    }
    if (storage.getBytesLength("pitch-pid") == sizeof(savedGains) &&
        storage.getBytes("pitch-pid", &savedGains, sizeof(savedGains)) == sizeof(savedGains) &&
        validGains(savedGains)) {
      gains = savedGains;
    }
  }
  imuReady = imu.setup(imuOffsets);
  pitchControl.SetOutputLimits(-255, 255);
  pitchControl.SetSampleTime(5);
  applyGains(gains);
  runLog.init();
  bleInit();
  timerInit();
  Serial.println("Balancio ready. With motors disabled, send C for IMU calibration or B for reversal assist.");
}

void loop() {
  if (!controlFlag) {
    return;
  }
  controlFlag = false;

  float unused;
  const bool freshReading = imuReady && imu.getYPR(state.yaw, unused, state.pitch);
  const uint32_t now = millis();
  if (freshReading) {
    hasSample = true;
    sampleMs = now;
  }
  handleEnableButton(now);
  if (!imuFresh(now)) {
    enabled = false;
  }
  checkTune(now);
  serviceBle(now);
  updateStateFeedback(now, freshReading);
  if (!stateFeedback) {
    updateMotors(now, freshReading);
  }

  const bool fallen = hasSample && !state.isPitchWithinRange();
  if (enabled) {
    bleNotifyStatus(fallen);
  }
  digitalWrite(PIN_LEDR, enabled && fallen ? HIGH : LOW);
  report(now, freshReading);

  const int key = Serial.read();
  if (key == 'c' || key == 'C') {
    runImuCalibration();
  } else if (key == 'm' || key == 'M') {
    runMotorTest(false);
  } else if (key == 'q' || key == 'Q') {
    if (enabled || tune.active) {
      Serial.println("Disable the motors before changing the controller.");
    } else {
      stateFeedback = !stateFeedback;
      Serial.printf("Controller: %s\n", stateFeedback ? "state feedback" : "PID");
    }
  } else if (key == 'p' || key == 'P') {
    if (enabled || tune.active) {
      Serial.println("Disable the motors before changing the controller.");
    } else {
      switchPredictive();
    }
  } else if (key == 'g' || key == 'G') {
    route = route == Route::kNone ? Route::kLine : route == Route::kLine ? Route::kSquare : Route::kNone;
    Serial.printf("After enabling: %s\n", route == Route::kNone   ? "stand"
                                         : route == Route::kLine ? "drive 1 m"
                                                                 : "drive a 0.5 m square");
  } else if ((key == 'd' || key == 'D') && !enabled) {
    runLog.dump();
  } else if (key == 'l' || key == 'L') {
    logging = !logging;
  } else if (key == 'n' || key == 'N') {
    runMotorTest(true);
  } else if (key == 'b' || key == 'B') {
    if (enabled || tune.active) {
      Serial.println("Disable the motors before adjusting reversal assist.");
    } else {
      Serial.printf("Reversal assist: +%d PWM (0 = off).\n", motors.cycleReversalAssist());
    }
  }
}
