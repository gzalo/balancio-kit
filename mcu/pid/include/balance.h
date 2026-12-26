#pragma once

#include <algorithm>
#include <cmath>

#include "mpc.h"

struct BalanceTuning {
  float friction;                    // Of the gears, as duty
  float compensation;                // The part of it the motors make up for
  float dither;                      // Duty added and subtracted in turn, so the gears cross their play
  float balanceLean, maxBalanceLean; // Starting guess and limit of the lean at which it balances [rad]
  float adaptation;                  // Of that lean, to a lasting position error [rad/s per m]
  bool filterUpright;                // The filter's model takes the lean relative to it
  float realPerEstimated;            // Distance. The filter overestimates it.
  float turnDuty;                    // Added to one wheel and taken from the other to turn
  BalanceFilter filter;
};
constexpr BalanceTuning kLqrTuning = {
    0.075f, 0.0375f, 0, 0.0149f, 0.07f, 0.02f, false, 0.79f, 0, // 0.87 m measured for 1.10 m, once
    {{{1.0028304f, 0.014338716f, 0.009536366f}, {-0.0057498537f, 0.79047128f, 0.0068807498f}, {0.55352525f, 2.7093267f, 0.91342265f}},
     {-0.014006058f, 0.20466766f, -2.6464703f},
     {{0.033442238f, 0.0010295734f}, {0.016370173f, 0.0083645761f}, {0.0041182937f, 0.96377251f}}}};
// Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
constexpr BalanceTuning kMpcTuning = {
    0.0434f, 0, 0.15f, 0.07f, 0.16f, 0.005f, true, 0.60f, 0.03f, mpc_weights::kFilter};

// Balancing at 100 Hz with a Kalman filter and either an LQR or the MPC of mpc.h, from the raw gyro and
// accelerometer.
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
    yawRate_ = yawGyro - yawBias_;
    heading_ += yawRate_ * kDt;
    const float accelLean = std::atan2(-accelForward, accelUp);
    if (!started_) {
      lean_ = accelLean;
      started_ = true;
    }
    lean_ += rate_ * kDt;
    const float norm = std::sqrt(accelUp * accelUp + accelForward * accelForward);
    if (std::fabs(norm - 1.0f) < 0.15f) lean_ += kDt / 1.5f * (accelLean - lean_);
  }

  // Before a run: predictive if step() will get an MPC.
  void reset(bool predictive = false) {
    tuning_ = predictive ? &kMpcTuning : &kLqrTuning;
    x_[0] = lean_;
    x_[1] = 0;
    x_[2] = rate_;
    position_ = aside_ = remaining_ = target_ = travelled_ = heading_ = 0;
    headingTarget_ = done_ = straight_ = 0;
    balanceLean_ = tuning_->balanceLean;
    std::fill(sent_, sent_ + 3, 0.0f);
    std::fill(applied_, applied_ + 4, Duty{0, 0});
    feedback_[0] = feedback_[1] = 0;
  }

  // Drive this far [m] from here.
  void drive(float distance) { remaining_ = distance / tuning_->realPerEstimated; }

  // Drive a square to the left with rounded corners, this wide [m], and end where it started. It starts
  // at the end of a corner.
  void square(float side) {
    straight_ = side - 2 * kCornerRadius - kCornerRamp;
    done_ = 0;
    drive(lap());
  }

  float lap() const { return 4 * (straight_ + kCorner); }

  bool moving() const { return remaining_ != 0; }

  // Of the path [1/m, left positive], after this distance. It ramps up and down in the corners.
  float curvature(float distance) const {
    if (straight_ <= 0) return 0;
    const float corner = std::fmod(distance, straight_ + kCorner) - straight_;
    const float inside = std::min(corner, kCorner - corner) / kCornerRamp;
    return std::max(0.0f, std::min(inside, 1.0f)) / kCornerRadius;
  }

  // With an MPC, it decides the duties. Reset both before a run.
  Duty step(Mpc *mpc = nullptr) {
    const float move = advance(target_, remaining_);
    // The duty that keeps the wheels at the target speed; feedback acts on the difference.
    const float cruise = target_ * kDutyPerSpeed + kFriction * std::tanh(target_ / 0.03f);
    // Gear friction takes part of the duty, against the wheel's motion.
    const float duty = (applied_[3].left + applied_[3].right) / 2 - friction(x_[1] / 0.033f - x_[2]);
    // The model's lean is relative to the balance point.
    const float upright = tuning_->filterUpright ? balanceLean_ : 0;
    const BalanceFilter &filter = tuning_->filter;
    float p[3];
    for (int i = 0; i < 3; ++i)
      p[i] = filter.a[i][0] * (x_[0] - upright) + filter.a[i][1] * x_[1] + filter.a[i][2] * x_[2] + filter.b[i] * duty;
    p[0] += upright;
    const float e0 = lean_ - p[0], e1 = rate_ - p[2];
    for (int i = 0; i < 3; ++i) x_[i] = p[i] + filter.l[i][0] * e0 + filter.l[i][1] * e1;
    travelled_ += x_[1] * kDt;
    // Follow the path from where the robot is on it, not from where it should be: it would cut the corners
    // when it is late. position_ is how far it is ahead, aside_ how far to the left of the path.
    const float off = heading_ - headingTarget_, along = x_[1] * kDt * std::cos(off);
    headingTarget_ += turn(done_, along);
    aside_ = std::max(-0.5f, std::min(aside_ + x_[1] * kDt * std::sin(off), 0.5f));
    position_ = std::max(-0.5f, std::min(position_ + along - move, 0.5f));
    // A lasting position error means the balance point is off.
    const float most = tuning_->maxBalanceLean;
    balanceLean_ = std::max(-most, std::min(balanceLean_ - tuning_->adaptation * position_ * kDt, most));
    const Duty out = mpc ? predictive(*mpc) : linear(cruise);
    std::copy_backward(applied_, applied_ + 3, applied_ + 4);
    applied_[0] = out;
    return out;
  }

  float lean() const { return lean_; }
  float speed() const { return x_[1]; }
  float travelled() const { return travelled_ * tuning_->realPerEstimated; }
  float heading() const { return heading_; }
  float headingError() const { return heading_ - headingWanted(); }

private:
  // One sample of the speed profile: speed up and brake at kAccel, so that it stops where asked.
  static float advance(float &speed, float &remaining) {
    const float top = std::min(kSpeed, std::sqrt(2 * kAccel * std::fabs(remaining)));
    const float wanted = std::fabs(remaining) < 0.002f ? 0.0f : std::copysign(top, remaining);
    speed += std::max(-kAccel * kDt, std::min(wanted - speed, kAccel * kDt));
    const float move = speed * kDt;
    remaining = wanted == 0 && speed == 0 ? 0 : remaining - move;
    return move;
  }

  // The change of heading of the path along that move.
  float turn(float &done, float move) const {
    const float real = move * tuning_->realPerEstimated;
    done += real;
    return curvature(done) * real;
  }

  // The heading that brings it back to its line while it drives.
  float headingWanted() const {
    return headingTarget_ - std::max(-0.4f, std::min(kSteer * aside_, 0.4f)) * target_ / kSpeed;
  }

  Duty predictive(Mpc &mpc) {
    // The duty chosen now acts in 3 samples: predict the state until then with the duties on their way.
    float x[Mpc::NX] = {position_, x_[0] - balanceLean_, heading_, x_[1], x_[2], yawRate_};
    float target = target_, remaining = remaining_, ahead = 0;
    float done = done_, turnRate = 0, turnAhead = headingWanted();
    const auto advanceAll = [&] {
      const float move = advance(target, remaining), turned = turn(done, move);
      ahead += move;
      turnAhead += turned;
      turnRate = turned / kDt;
    };
    for (int i = 2; i >= 0; --i) {
      const float lost = friction(x[3] / 0.033f - x[4]);
      const float u[2] = {applied_[i].left - lost, applied_[i].right - lost};
      float next[Mpc::NX];
      Mpc::simulate(x, u, kDt, next);
      std::copy(next, next + Mpc::NX, x);
      advanceAll();
    }
    float ref[Mpc::N + 1][Mpc::NX]{};
    const float turning = tuning_->turnDuty * std::tanh(turnRate / 0.2f);
    const float cruise = target * kDutyPerSpeed;
    const float moving = (tuning_->friction - tuning_->compensation) * std::tanh(target / 0.03f);
    for (int k = 0; k <= Mpc::N; ++k) {
      ref[k][0] = ahead;
      ref[k][2] = turnAhead;
      ref[k][3] = target;
      ref[k][5] = turnRate;
      for (int i = 0; i < 2; ++i) advanceAll(); // 2 samples per stage
    }
    const float *u = mpc.solve(x, ref, feedback_, cruise);
    std::copy(u, u + 2, feedback_);
    halfStage_ = !halfStage_;
    if (!halfStage_) mpc.shift();
    dither_ = !dither_;
    const float shake = moving + (dither_ ? tuning_->dither : -tuning_->dither);
    return {wheel(u[0] + shake - turning), wheel(u[1] + shake + turning)};
  }

  Duty linear(float cruise) {
    float u = cruise - (kK[0] * position_ + kK[1] * (x_[0] - balanceLean_) + kK[2] * (x_[1] - target_) + kK[3] * x_[2] +
                kK[4] * (sent_[0] - cruise) + kK[5] * (sent_[1] - cruise) +
                         kK[6] * (sent_[2] - cruise));
    u = std::max(-1.0f, std::min(u, 1.0f));
    std::copy_backward(sent_, sent_ + 2, sent_ + 3);
    sent_[0] = u;
    const float turn = std::max(-0.12f, std::min(-0.16f * (heading_ - headingWanted()), 0.12f)); // Hold the heading
    return {wheel(u - turn), wheel(u + turn)};
  }

  // Duty lost to friction at this wheel speed, relative to the body [rad/s].
  float friction(float speed) const {
    return tuning_->friction * std::tanh(speed / 0.5f);
  }

  float wheel(float u) const {
    const float extra = tuning_->compensation * std::tanh(u / 0.03f);
    return std::max(-1.0f, std::min(u + extra, 1.0f));
  }

  static constexpr float kSpeed = 0.15f; // Cruise speed for drive() [m/s]
  static constexpr float kAccel = 0.10f; // [m/s^2]
  static constexpr float kCornerRadius = 0.15f, kCornerRamp = 0.08f; // Of the curvature [m]
  static constexpr float kCorner = 1.5708f * kCornerRadius + kCornerRamp; // Length [m]
  static constexpr float kSteer = 3.0f;                       // Towards the line [rad/m]
  static constexpr float kDutyPerSpeed = 1.0f / (0.033f * 29.6f); // Measured, wheels off the ground
  static constexpr float kDt = 0.01f;
  static constexpr float kFriction = 0.0375f; // Half the measured friction, as duty
  // position, lean, speed, lean rate, last three duties (the motors answer ~28 ms late)
  static constexpr float kK[7] = {-0.40329235f, -0.8859027f, -0.96819033f, -0.097649533f, -0.48110979f, 0.095050547f, 0.095145471f};

  bool started_ = false, halfStage_ = false, dither_ = false;
  float bias_ = 0, yawBias_ = 0, lean_ = 0, rate_ = 0, heading_ = 0, yawRate_ = 0;
  float position_ = 0, remaining_ = 0, target_ = 0, travelled_ = 0, balanceLean_ = 0;
  const BalanceTuning *tuning_ = &kLqrTuning;
  float aside_ = 0, headingTarget_ = 0, done_ = 0, straight_ = 0;
  float x_[3]{};
  float sent_[3]{};     // LQR feedback duties, newest first
  float feedback_[2]{}; // Last MPC duties, before the friction compensation
  Duty applied_[4]{};   // Duties at the motors, newest first
};
