#pragma once

#include <algorithm>
#include <cmath>

// State-feedback balancing (LQR with a Kalman filter) at 100 Hz, from the raw gyro and accelerometer.
// The DMP angle overshoots by ~17 % in motion, so it isn't used. The filter gets the wheel speed from
// the motor model: gains fitted to this robot at 7.6 V.
// Signs: lean, speed and duty are positive forward. The motor PWM is the opposite of the duty.
class BalanceController {
public:
  static constexpr float kStartLean = 0.20f;
  static constexpr float kFallLean = 0.60f;

  struct Duty {
    float left, right;
  };

  // Every IMU sample, motors on or off. Gyro [rad/s] about the axle and the vertical axis, accel [g]
  // along the up and forward axes.
  void sense(float gyro, float yawGyro, float accelUp, float accelForward, bool motorsOff) {
    if (motorsOff && std::fabs(gyro) < 0.03f && std::fabs(yawGyro) < 0.03f) {
      bias_ += 0.01f * (gyro - bias_);
      yawBias_ += 0.01f * (yawGyro - yawBias_);
    }
    rate_ = gyro - bias_;
    heading_ += (yawGyro - yawBias_) * kDt;
    const float accelLean = std::atan2(-accelForward, accelUp);
    if (!started_) {
      lean_ = accelLean;
      started_ = true;
    }
    lean_ += rate_ * kDt;
    const float norm = std::sqrt(accelUp * accelUp + accelForward * accelForward);
    if (std::fabs(norm - 1.0f) < 0.15f) lean_ += kDt / 1.5f * (accelLean - lean_);
  }

  void reset() {
    x_[0] = lean_;
    x_[1] = 0;
    x_[2] = rate_;
    position_ = remaining_ = target_ = travelled_ = heading_ = 0;
    balanceLean_ = kBalanceLean;
    std::fill(sent_, sent_ + 3, 0.0f);
    std::fill(applied_, applied_ + 4, 0.0f);
  }

  // Drive this far [m] from here.
  void drive(float distance) { remaining_ = distance / kRealPerEstimated; }

  Duty step() {
    // Speed up and brake at kAccel, so that it stops where asked.
    const float top = std::min(kSpeed, std::sqrt(2 * kAccel * std::fabs(remaining_)));
    const float wanted = std::fabs(remaining_) < 0.002f ? 0.0f : std::copysign(top, remaining_);
    target_ += std::max(-kAccel * kDt, std::min(wanted - target_, kAccel * kDt));
    const float move = target_ * kDt;
    remaining_ -= move;
    // The duty that keeps the wheels at the target speed; feedback acts on the difference.
    const float cruise = target_ * kDutyPerSpeed + kFriction * std::tanh(target_ / 0.03f);
    // Gear friction takes part of the duty, against the wheel's motion.
    const float duty = applied_[3] - 2 * kFriction * std::tanh((x_[1] / 0.033f - x_[2]) / 0.5f);
    float p[3];
    for (int i = 0; i < 3; ++i)
      p[i] = kA[i][0] * x_[0] + kA[i][1] * x_[1] + kA[i][2] * x_[2] + kB[i] * duty;
    const float e0 = lean_ - p[0], e1 = rate_ - p[2];
    for (int i = 0; i < 3; ++i) x_[i] = p[i] + kL[i][0] * e0 + kL[i][1] * e1;
    travelled_ += x_[1] * kDt;
    position_ = std::max(-0.5f, std::min(position_ + x_[1] * kDt - move, 0.5f));
    // A lasting position error means the balance point is off.
    balanceLean_ = std::max(-0.07f, std::min(balanceLean_ - 0.02f * position_ * kDt, 0.07f));
    float u = cruise - (kK[0] * position_ + kK[1] * (x_[0] - balanceLean_) + kK[2] * (x_[1] - target_) + kK[3] * x_[2] +
                kK[4] * (sent_[0] - cruise) + kK[5] * (sent_[1] - cruise) +
                         kK[6] * (sent_[2] - cruise));
    u = std::max(-1.0f, std::min(u, 1.0f));
    std::copy_backward(sent_, sent_ + 2, sent_ + 3);
    sent_[0] = u;
    const float turn = std::max(-0.12f, std::min(-0.16f * heading_, 0.12f)); // Hold the heading
    const Duty out{wheel(u - turn), wheel(u + turn)};
    std::copy_backward(applied_, applied_ + 3, applied_ + 4);
    applied_[0] = (out.left + out.right) / 2;
    return out;
  }

  float lean() const { return lean_; }
  float speed() const { return x_[1]; }
  float travelled() const { return travelled_ * kRealPerEstimated; }
  float heading() const { return heading_; }

private:
  static float wheel(float u) {
    return std::max(-1.0f, std::min(u + kFriction * std::tanh(u / 0.03f), 1.0f));
  }

  // The filter overestimates distance: 1.10 m for a measured 0.87 m, in one untethered run.
  static constexpr float kRealPerEstimated = 0.79f;
  static constexpr float kSpeed = 0.15f; // Cruise speed for drive() [m/s]
  static constexpr float kAccel = 0.10f; // [m/s^2]
  static constexpr float kDutyPerSpeed = 1.0f / (0.033f * 29.6f); // Measured, wheels off the ground
  static constexpr float kDt = 0.01f;
  static constexpr float kBalanceLean = 0.0149f; // Starting guess of the lean at which it balances [rad]
  static constexpr float kFriction = 0.0375f;    // Half the measured friction, as duty
  static constexpr float kA[3][3] = {{1.0028304f, 0.014338716f, 0.009536366f},
                                     {-0.0057498537f, 0.79047128f, 0.0068807498f},
                                     {0.55352525f, 2.7093267f, 0.91342265f}};
  static constexpr float kB[3] = {-0.014006058f, 0.20466766f, -2.6464703f};
  static constexpr float kL[3][2] = {{0.033442238f, 0.0010295734f}, {0.016370173f, 0.0083645761f}, {0.0041182937f, 0.96377251f}};
  // position, lean, speed, lean rate, last three duties (the motors answer ~28 ms late)
  static constexpr float kK[7] = {-0.40329235f, -0.8859027f, -0.96819033f, -0.097649533f, -0.48110979f, 0.095050547f, 0.095145471f};

  bool started_ = false;
  float bias_ = 0, yawBias_ = 0, lean_ = 0, rate_ = 0, heading_ = 0;
  float position_ = 0, remaining_ = 0, target_ = 0, travelled_ = 0, balanceLean_ = kBalanceLean;
  float x_[3]{};
  float sent_[3]{};    // Feedback duties, newest first
  float applied_[4]{}; // Mean duties at the motors, newest first
};
