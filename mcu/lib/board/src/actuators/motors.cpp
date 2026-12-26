#include <board/actuators/motors.h>
#include <board/pins.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <esp32-hal-gpio.h>
#include <esp32-hal-ledc.h>

namespace {
constexpr int kMaxPwm = 255;
constexpr int kPwmFrequency = 20000;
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
    : left_{pins::kIn2, pins::kIn1, 0, 1}, right_{pins::kIn3, pins::kIn4, 2, 3} {}

void Motors::Wheel::init() {
  ledcSetup(forwardChannel, kPwmFrequency, 8);
  ledcSetup(reverseChannel, kPwmFrequency, 8);
  ledcAttachPin(forwardPin, forwardChannel);
  ledcAttachPin(reversePin, reverseChannel);
}

void Motors::begin() {
  pinMode(pins::kMotorEnable, OUTPUT);
  left_.init();
  right_.init();
  stop();
}

void Motors::Wheel::apply(int pwm) {
  pwm = limitPwm(pwm);
  // Slow decay: one input stays high and the other pulses low, so the motor brakes between pulses.
  ledcWrite(forwardChannel, pwm >= 0 ? kMaxPwm : kMaxPwm + pwm);
  ledcWrite(reverseChannel, pwm >= 0 ? kMaxPwm - pwm : kMaxPwm);
  output.pwm = pwm;
}

void Motors::Wheel::stop() {
  requested = 0;
  direction = pendingDirection = assistDirection = 0;
  ledcWrite(forwardChannel, 0);
  ledcWrite(reverseChannel, 0);
  output.pwm = 0;
}

void Motors::stop() {
  digitalWrite(pins::kMotorEnable, LOW);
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

void Motors::drive(const balancio::MotorCommand &command, uint32_t now) {
  const int leftWheel = static_cast<int>(std::lround(command.left * kMaxPwm));
  const int rightWheel = static_cast<int>(std::lround(command.right * kMaxPwm));
  drivePwm(-rightWheel, -leftWheel, now);
}

void Motors::drivePwm(int leftPwm, int rightPwm, uint32_t now) {
  const int assist = leftPwm == rightPwm ? reversalAssist_ : 0;
  left_.command(leftPwm, now, assist);
  right_.command(rightPwm, now, assist);
  digitalWrite(pins::kMotorEnable, HIGH);
}

void Motors::refresh(uint32_t now) {
  left_.refresh(now, reversalAssist_);
  right_.refresh(now, reversalAssist_);
}

int Motors::cycleReversalAssist() {
  reversalAssist_ = (reversalAssist_ + kAssistStep) % (kMaxAssist + kAssistStep);
  return reversalAssist_;
}
