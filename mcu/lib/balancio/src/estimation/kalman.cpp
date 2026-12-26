#include <balancio/estimation/kalman.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

#include "../control/mpc/weights.h"

namespace balancio::estimation {

constexpr KalmanTuning kFittedKalman = {
    0.075f,  // friction
    0.0149f, // initialBalanceLean
    0.07f,   // maxBalanceLean
    0.02f,   // balanceAdaptation
    false,   // modelIsRelative
    0.79f,   // distanceScale: 0.87 m measured for 1.10 m estimated, once
    {{{1.0028304f, 0.014338716f, 0.009536366f},
      {-0.0057498537f, 0.79047128f, 0.0068807498f},
      {0.55352525f, 2.7093267f, 0.91342265f}},
     {-0.014006058f, 0.20466766f, -2.6464703f},
     {{0.033442238f, 0.0010295734f}, {0.016370173f, 0.0083645761f}, {0.0041182937f, 0.96377251f}}}};

// Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
constexpr KalmanTuning kModelKalman = {
    0.0434f, // friction
    0.07f,   // initialBalanceLean
    0.16f,   // maxBalanceLean
    0.005f,  // balanceAdaptation
    true,    // modelIsRelative
    0.60f,   // distanceScale: from the simulated robots
    control::mpc_weights::kKalman};

void Kalman::update(const ImuSample &sample, const MotorCommand &acting) {
  measuredLeanRate_ = sample.leanRate - leanRateBias_;
  turnRate_ = sample.turnRate - turnRateBias_;
  heading_ += turnRate_ * kSamplePeriod;
  measureLean(sample);
  runFilter((acting.left + acting.right) / 2);
}

RobotState Kalman::state() const {
  RobotState state;
  state.leanFromVertical = measuredLean_; // Measured, not filtered: it decides whether the robot has fallen
  state.leanFromBalance = filtered_[kLean] - balanceLean_;
  state.leanRate = filtered_[kLeanRate];
  state.speed = filtered_[kSpeed];
  state.heading = heading_;
  state.turnRate = turnRate_;
  state.travelled = travelled_ * tuning_.distanceScale;
  return state;
}

void Kalman::learnAtRest(const ImuSample &sample) {
  constexpr float kStill = 0.03f;   // [rad/s]
  constexpr float kLearning = 0.01f; // Per sample: it takes about a second
  if (std::fabs(sample.leanRate) >= kStill || std::fabs(sample.turnRate) >= kStill) return;
  leanRateBias_ += kLearning * (sample.leanRate - leanRateBias_);
  turnRateBias_ += kLearning * (sample.turnRate - turnRateBias_);
}

// Follows the gyro, and drifts towards the accelerometer's lean over kCorrectionTime.
void Kalman::measureLean(const ImuSample &sample) {
  constexpr float kCorrectionTime = 1.5f; // [s]
  const float accelLean = std::atan2(-sample.accelForward, sample.accelUp);
  if (!hasMeasuredLean_) {
    measuredLean_ = accelLean;
    hasMeasuredLean_ = true;
  }
  measuredLean_ += measuredLeanRate_ * kSamplePeriod;
  // The accelerometer only shows which way is down if it measures gravity and little else.
  const float norm = std::sqrt(sample.accelUp * sample.accelUp + sample.accelForward * sample.accelForward);
  if (std::fabs(norm - 1.0f) < 0.15f) {
    measuredLean_ += kSamplePeriod / kCorrectionTime * (accelLean - measuredLean_);
  }
}

void Kalman::start() {
  filtered_[kLean] = measuredLean_;
  filtered_[kSpeed] = 0;
  filtered_[kLeanRate] = measuredLeanRate_;
  heading_ = travelled_ = 0;
  balanceLean_ = tuning_.initialBalanceLean;
  runFilter(0);
}

void Kalman::learnFromPath(float positionError) {
  const float most = tuning_.maxBalanceLean;
  balanceLean_ -= tuning_.balanceAdaptation * positionError * kSamplePeriod;
  balanceLean_ = std::max(-most, std::min(balanceLean_, most));
}

void Kalman::runFilter(float duty) {
  const KalmanGains &gains = tuning_.gains;
  const float effectiveDuty = duty - gearFriction(tuning_.friction, filtered_[kSpeed], filtered_[kLeanRate]);
  const float modelUpright = tuning_.modelIsRelative ? balanceLean_ : 0;

  float predicted[kStates];
  for (int i = 0; i < kStates; ++i) {
    predicted[i] = gains.transition[i][kLean] * (filtered_[kLean] - modelUpright) +
                   gains.transition[i][kSpeed] * filtered_[kSpeed] +
                   gains.transition[i][kLeanRate] * filtered_[kLeanRate] + gains.input[i] * effectiveDuty;
  }
  predicted[kLean] += modelUpright;

  const float leanError = measuredLean_ - predicted[kLean];
  const float leanRateError = measuredLeanRate_ - predicted[kLeanRate];
  for (int i = 0; i < kStates; ++i) {
    filtered_[i] = predicted[i] + gains.correction[i][0] * leanError + gains.correction[i][1] * leanRateError;
  }

  travelled_ += filtered_[kSpeed] * kSamplePeriod;
}

} // namespace balancio::estimation
