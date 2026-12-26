#include "remote.h"

#include <Arduino.h>
#include <cmath>

namespace {
constexpr char kGainsKey[] = "pitch-pid";
constexpr uint32_t kTimeoutMs = 1500;
constexpr uint32_t kPulseHalfMs = 600;
constexpr float kPulseLean = 0.035f;
constexpr float kStartLimit = 0.15f;
constexpr float kStopLimit = 0.30f;
constexpr float kSaturated = 254.0f / 255;
constexpr uint32_t kSaturatedMs = 350;
} // namespace

void Remote::begin() {
  balancio::control::PidGains saved;
  if (board_.settings.load(kGainsKey, saved) && saved.valid()) {
    pid_.gains = saved;
  }
  bleBegin();
}

void Remote::update(uint32_t now) {
  checkSession(now);
  serve(now);
  if (session_.active) {
    const float half = now - session_.pulseStart < kPulseHalfMs ? kPulseLean : -kPulseLean;
    pid_.driveCommand = {session_.pulsing ? half : 0, 0};
  }
}

void Remote::report(uint32_t now) {
  if (runner_.enabled()) {
    bleNotifyStatus(runner_.hasFallen());
  }
  if (runner_.hasNewSample() && now - lastTelemetry_ >= 40) {
    lastTelemetry_ = now;
    const float pwm = (board_.motors.leftOutput().pwm + board_.motors.rightOutput().pwm) / 2.0f;
    bleTuneTelemetry(flags(now), leanError(), pwm, runner_.sampleMs());
  }
}

void Remote::clearCommand() {
  pid_.driveCommand = {0, 0};
  bleClearMotion();
}

uint8_t Remote::flags(uint32_t now) const {
  uint8_t flags = 0;
  if (runner_.enabled()) flags |= tuneEnabled;
  if (runner_.imuIsFresh(now)) flags |= tuneImuReady;
  if (session_.active) flags |= tuneActive;
  if (session_.pulsing) flags |= tunePulse;
  return flags;
}

void Remote::endSession() {
  session_ = {};
  runner_.disable();
  clearCommand();
}

void Remote::abortSession(const char *reason, uint32_t now) {
  pid_.gains = session_.previous;
  endSession();
  Serial.println(reason);
  bleTuneTelemetry(flags(now), leanError(), 0, runner_.sampleMs());
}

void Remote::checkSession(uint32_t now) {
  if (!session_.active) {
    return;
  }
  if (!runner_.enabled() || !runner_.imuIsFresh(now) || std::abs(leanError()) > kStopLimit || !bleConnected() ||
      session_.connection != bleConnection() || now - session_.heartbeat >= kTimeoutMs) {
    abortSession("PID tuning stopped. Previous gains restored and motors disabled.", now);
    return;
  }
  if (session_.pulsing && now - session_.pulseStart >= 2 * kPulseHalfMs) {
    session_.pulsing = false;
  }
  if (std::abs(runner_.command().left + runner_.command().right) / 2 < kSaturated) {
    session_.saturatedSince = 0;
  } else if (session_.saturatedSince == 0) {
    session_.saturatedSince = now;
  } else if (now - session_.saturatedSince >= kSaturatedMs) {
    abortSession("PID tuning stopped after sustained PWM saturation.", now);
  }
}

void Remote::serve(uint32_t now) {
  if (lastConnection_ != bleConnection()) {
    lastConnection_ = bleConnection();
    pid_.driveCommand = {0, 0};
  }

  TuneCommand command;
  while (bleReadTuneCommand(command)) {
    if (!bleConnected() || command.connection != bleConnection()) {
      continue;
    }
    if (command.opcode == 'H') {
      if (session_.active && session_.connection == command.connection) {
        session_.heartbeat = now;
      }
    } else {
      const TuneResult result = handle(command, now);
      bleTuneReply(command, result, flags(now), pid_.gains);
    }
  }
  if (!session_.active && bleConnected()) {
    bleReadMotion(pid_.driveCommand);
  }
}

TuneResult Remote::handle(const TuneCommand &command, uint32_t now) {
  const bool upright = std::abs(leanError()) <= kStartLimit;
  if (command.opcode == 'R') {
    return TuneResult::ok;
  }
  if (command.opcode == 'B') {
    if (&balancer_.controller() != &pid_ || session_.active || !runner_.enabled() || !runner_.imuIsFresh(now) || !upright) {
      return TuneResult::notReady;
    }
    session_.active = true;
    session_.connection = command.connection;
    session_.heartbeat = now;
    session_.previous = pid_.gains;
    clearCommand();
    Serial.println("Pitch PID tuning started.");
    return TuneResult::ok;
  }
  if (!session_.active || session_.connection != command.connection) {
    return TuneResult::inactive;
  }
  if (command.opcode == 'X') {
    abortSession("PID tuning canceled. Previous gains restored and motors disabled.", now);
    return TuneResult::ok;
  }
  if (session_.pulsing) {
    return TuneResult::notReady;
  }
  switch (command.opcode) {
    case 'G':
      if (!command.gains.valid()) {
        return TuneResult::invalid;
      }
      pid_.gains = command.gains;
      return TuneResult::ok;
    case 'E':
      if (!upright) {
        return TuneResult::notReady;
      }
      session_.pulsing = true;
      session_.pulseStart = now;
      return TuneResult::ok;
    case 'K':
    case 'S': {
      if (!upright) {
        return TuneResult::notReady;
      }
      const balancio::control::PidGains previous = session_.previous;
      endSession(); // Flash writes run with motor outputs stopped.
      if (command.opcode == 'S' && !board_.settings.save(kGainsKey, pid_.gains)) {
        pid_.gains = previous;
        Serial.println("PID save failed. Previous gains restored.");
        return TuneResult::saveFailed;
      }
      Serial.printf("PID tuning complete. P %.3f I %.3f D %.3f\n", pid_.gains.kp, pid_.gains.ki, pid_.gains.kd);
      return TuneResult::ok;
    }
    default:
      return TuneResult::invalid;
  }
}
