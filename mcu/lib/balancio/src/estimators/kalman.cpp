#include <balancio/estimators/kalman.h>

#include <algorithm>
#include <cmath>

#include "../controllers/mpc/weights.h"
#include <balancio/plant.h>

namespace balancio {

constexpr KalmanTuning kFittedKalman = {
    0.075f, 0.0149f, 0.07f, 0.02f, false, 0.79f, // 0.87 m measured for 1.10 m, once
    {{{1.0028304f, 0.014338716f, 0.009536366f}, {-0.0057498537f, 0.79047128f, 0.0068807498f}, {0.55352525f, 2.7093267f, 0.91342265f}},
     {-0.014006058f, 0.20466766f, -2.6464703f},
     {{0.033442238f, 0.0010295734f}, {0.016370173f, 0.0083645761f}, {0.0041182937f, 0.96377251f}}}};

// Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
constexpr KalmanTuning kModelKalman = {0.0434f, 0.07f, 0.16f, 0.005f, true, 0.60f, mpc_weights::kKalman};

void KalmanEstimator::update(const ImuSample &sample, const DutyHistory &sent, bool resting) {
  if (resting && std::fabs(sample.leanRate) < 0.03f && std::fabs(sample.turnRate) < 0.03f) {
    bias_ += 0.01f * (sample.leanRate - bias_);
    turnBias_ += 0.01f * (sample.turnRate - turnBias_);
  }
  rate_ = sample.leanRate - bias_;
  state_.turnRate = sample.turnRate - turnBias_;
  state_.heading += state_.turnRate * kDt;
  const float accelLean = std::atan2(-sample.accelForward, sample.accelUp);
  if (!started_) {
    state_.tilt = accelLean;
    started_ = true;
  }
  state_.tilt += rate_ * kDt;
  const float norm = std::sqrt(sample.accelUp * sample.accelUp + sample.accelForward * sample.accelForward);
  if (std::fabs(norm - 1.0f) < 0.15f) state_.tilt += kDt / 1.5f * (accelLean - state_.tilt);
  filter((sent.back().left + sent.back().right) / 2);
}

void KalmanEstimator::start() {
  x_[0] = state_.tilt;
  x_[1] = 0;
  x_[2] = rate_;
  state_.heading = travelled_ = 0;
  balanceLean_ = tuning_.balanceLean;
  filter(0);
}

void KalmanEstimator::correctBalance(float ahead) {
  const float most = tuning_.maxBalanceLean;
  balanceLean_ = std::max(-most, std::min(balanceLean_ - tuning_.adaptation * ahead * kDt, most));
  state_.lean = x_[0] - balanceLean_;
}

void KalmanEstimator::filter(float sent) {
  // Gear friction takes part of the duty, against the wheel's motion.
  const float duty = sent - gearFriction(tuning_.friction, x_[1], x_[2]);
  // The model's lean is relative to the balance point.
  const float upright = tuning_.filterUpright ? balanceLean_ : 0;
  const KalmanGains &gains = tuning_.gains;
  float p[3];
  for (int i = 0; i < 3; ++i)
    p[i] = gains.a[i][0] * (x_[0] - upright) + gains.a[i][1] * x_[1] + gains.a[i][2] * x_[2] + gains.b[i] * duty;
  p[0] += upright;
  const float e0 = state_.tilt - p[0], e1 = rate_ - p[2];
  for (int i = 0; i < 3; ++i) x_[i] = p[i] + gains.l[i][0] * e0 + gains.l[i][1] * e1;
  travelled_ += x_[1] * kDt;
  state_.lean = x_[0] - balanceLean_;
  state_.speed = x_[1];
  state_.leanRate = x_[2];
  state_.travelled = travelled_ * tuning_.distanceScale;
}

} // namespace balancio
