#include <Arduino.h>
#include <PID_v1.h>
#include <Preferences.h>
#include <cmath>

#include "ble.h"
#include "config.h"
#include "dc_motor.h"
#include "imu.h"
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
    if (tune.active || !enabled || !imuFresh(now) || std::abs(pitchError()) > kTuningStartLimit) {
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

void handleEnableButton(uint32_t now, bool reset = false) {
  static int stable = digitalRead(PIN_ENABLE_BUTTON);
  static int lastRead = stable;
  static uint32_t changedAt = now;
  const int reading = digitalRead(PIN_ENABLE_BUTTON);
  if (reset) {
    stable = lastRead = reading;
    changedAt = now;
    return;
  }
  if (reading != lastRead) {
    lastRead = reading;
    changedAt = now;
  }
  if (reading != stable && now - changedAt >= 40) {
    stable = reading;
    if (stable == LOW) {
      enabled = !enabled && imuFresh(now);
    }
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
  if (freshReading && now - lastSerial >= 100) {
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
  updateMotors(now, freshReading);

  const bool fallen = hasSample && !state.isPitchWithinRange();
  if (enabled) {
    bleNotifyStatus(fallen);
  }
  digitalWrite(PIN_LEDR, enabled && fallen ? HIGH : LOW);
  report(now, freshReading);

  const int key = Serial.read();
  if (key == 'c' || key == 'C') {
    runImuCalibration();
  } else if (key == 'b' || key == 'B') {
    if (enabled || tune.active) {
      Serial.println("Disable the motors before adjusting reversal assist.");
    } else {
      Serial.printf("Reversal assist: +%d PWM (0 = off).\n", motors.cycleReversalAssist());
    }
  }
}
