#pragma once

#include "../estimator.h"
#include "kalman_gains.h"

namespace balancio {

struct KalmanTuning {
  float friction;                    // Of the gears, as duty
  float balanceLean, maxBalanceLean; // Starting guess and limit of the lean at which it balances [rad]
  float adaptation;                  // Of that lean, to a lasting position error [rad/s per m]
  bool filterUpright;                // The filter's model takes the lean relative to it
  float distanceScale;               // The filter overestimates the distance
  KalmanGains gains;
};

extern const KalmanTuning kFittedKalman; // Fitted to this robot's runs with the LQR at 7.6 V
extern const KalmanTuning kModelKalman;  // With the MPC's model

// The lean comes from the raw gyro and accelerometer. A Kalman filter gets the speed from it through the
// motor model. The DMP angle overshoots by ~17 % in motion, so it isn't used.
class KalmanEstimator : public Estimator {
public:
  KalmanEstimator(const char *name, const KalmanTuning &tuning) : Estimator(name), tuning_(tuning) {}

  void update(const ImuSample &sample, const DutyHistory &sent, bool resting) override;
  void start() override;
  void correctBalance(float ahead) override;
  float distanceScale() const override { return tuning_.distanceScale; }

private:
  void filter(float sent);

  const KalmanTuning tuning_;
  bool started_ = false;
  float bias_ = 0, turnBias_ = 0; // Of the gyro [rad/s]
  float rate_ = 0;                // Measured lean rate
  float x_[3]{};                  // Tilt, speed, lean rate
  float balanceLean_ = 0, travelled_ = 0;
};

} // namespace balancio
