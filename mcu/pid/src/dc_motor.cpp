#include "dc_motor.h"
#include "config.h"

#include <algorithm>
#include <cstdlib>
#include <esp32-hal-gpio.h>
#include <esp32-hal-ledc.h>

namespace {
constexpr int kMaxPwm = 255;
constexpr int kPwmFrequency = 200;
constexpr int kMinReversalPwm = 12;
constexpr int kMaxAssistDemand = 90;
constexpr uint32_t kDirectionConfirmMs = 10;
constexpr uint32_t kIdleResetMs = 100;
constexpr uint32_t kAssistDurationMs = 20;
constexpr uint32_t kAssistCooldownMs = 120;
constexpr int kAssistStep = 4;
constexpr int kMaxAssist = 16;

int limitPwm(int pwm) {
  return std::max(-kMaxPwm, std::min(pwm, kMaxPwm));
}
} // namespace

Motors::Motors()
    : left_{PIN_ENA, PIN_IN2, PIN_IN1, 0}, right_{PIN_ENB, PIN_IN3, PIN_IN4, 1} {}

void Motors::Wheel::init() {
  pinMode(forwardPin, OUTPUT);
  pinMode(reversePin, OUTPUT);
  digitalWrite(forwardPin, LOW);
  digitalWrite(reversePin, LOW);
  ledcSetup(channel, kPwmFrequency, 8);
  ledcAttachPin(enablePin, channel);
  ledcWrite(channel, 0);
}

void Motors::init() {
  left_.init();
  right_.init();
  stop();
}

void Motors::Wheel::apply(int pwm) {
  pwm = limitPwm(pwm);
  if (pwm == output.pwm) {
    return;
  }

  if (pwm == 0 || output.pwm == 0 || (pwm > 0) != (output.pwm > 0)) {
    ledcWrite(channel, 0);
    // Release the old direction before asserting the opposite input.
    digitalWrite(forwardPin, LOW);
    digitalWrite(reversePin, LOW);
    if (pwm != 0) {
      digitalWrite(pwm > 0 ? forwardPin : reversePin, HIGH);
    }
  }
  if (pwm != 0) {
    ledcWrite(channel, std::abs(pwm));
  }
  output.pwm = pwm;
}

void Motors::Wheel::stop() {
  requested = 0;
  direction = pendingDirection = assistDirection = 0;
  apply(0);
}

void Motors::stop() {
  left_.stop();
  right_.stop();
}

void Motors::Wheel::command(int pwm, uint32_t now, int assist) {
  requested = limitPwm(pwm);
  const int magnitude = std::abs(requested);
  const int demand = magnitude < kMinReversalPwm ? 0 : (requested > 0 ? 1 : -1);
  if (demand != pendingDirection) {
    pendingDirection = demand;
    directionSince = now;
  }

  // Small commands still reach the motor. The threshold only filters reversal detection.
  if (assist == 0 || demand != assistDirection || magnitude > kMaxAssistDemand) {
    assistDirection = 0;
  }
  if (demand == 0) {
    if (now - directionSince >= kIdleResetMs) {
      direction = 0;
    }
  } else if (demand != direction && now - directionSince >= kDirectionConfirmMs) {
    if (direction != 0) {
      ++output.reversals;
      if (assist > 0 && magnitude <= kMaxAssistDemand && now - lastAssist >= kAssistCooldownMs) {
        assistDirection = demand;
        lastAssist = now;
      }
    }
    direction = demand;
  }

  refresh(now, assist);
}

void Motors::Wheel::refresh(uint32_t now, int assist) {
  const uint32_t elapsed = now - lastAssist;
  int extra = 0;
  if (assistDirection != 0 && elapsed < kAssistDurationMs) {
    const int remaining = static_cast<int>(kAssistDurationMs - elapsed);
    extra = assist * remaining / static_cast<int>(kAssistDurationMs);
  } else {
    assistDirection = 0;
  }
  apply(requested + assistDirection * extra);
}

void Motors::drive(int leftPwm, int rightPwm, uint32_t now, bool assistAllowed) {
  const int assist = assistAllowed ? reversalAssist_ : 0;
  left_.command(leftPwm, now, assist);
  right_.command(rightPwm, now, assist);
}

void Motors::refresh(uint32_t now) {
  left_.refresh(now, reversalAssist_);
  right_.refresh(now, reversalAssist_);
}

int Motors::cycleReversalAssist() {
  reversalAssist_ = (reversalAssist_ + kAssistStep) % (kMaxAssist + kAssistStep);
  return reversalAssist_;
}
