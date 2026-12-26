#pragma once

#include <balancio/estimation/estimator.h>
#include <balancio/robot_model.h>

namespace balancio::estimation {

/// The numbers of the filter's lean, speed and lean rate, in that order.
struct KalmanGains {
  float transition[3][3]; ///< How the state now depends on the one a sample before
  float input[3];         ///< And on the duty
  float correction[3][2]; ///< How much to trust the measured lean and lean rate over that prediction
};

struct KalmanTuning {
  float friction;           ///< Of the gears, as duty
  float initialBalanceLean; ///< First guess of the lean from vertical at which the robot balances [rad]
  float maxBalanceLean;     ///< Limit of what it learns about that, each way [rad]
  float balanceAdaptation;  ///< How fast it learns it from the position error [rad/s per m]
  bool modelIsRelative;     ///< The gains take the lean from the balance point instead of from vertical
  float distanceScale;      ///< See Traits::distanceScale
  KalmanGains gains;
};

/// Estimates everything, including the speed, which no sensor of the robot measures.
///
/// 1. The gyro gives the lean, and the accelerometer slowly corrects its drift.
/// 2. A Kalman filter predicts lean, speed and lean rate from the last command, with a model of the motors.
/// 3. The difference between the predicted and the measured lean corrects the speed too.
///
/// It doesn't use the DMP's lean, which overshoots by about 17 % in motion.
class Kalman : public Estimator {
public:
  Kalman(const char *name, const RobotModel &robot, const KalmanTuning &tuning)
      : Estimator(name, {true, tuning.distanceScale}), robot_(robot), tuning_(tuning) {}

  void start() override;
  void update(const ImuSample &sample, const control::MotorCommand &acting) override;
  RobotState state() const override;
  void learnAtRest(const ImuSample &sample) override;
  void learnFromPath(float positionError) override;

private:
  enum { kLean, kSpeed, kLeanRate, kStates };

  void measureLean(const ImuSample &sample);
  void runFilter(float duty);

  const RobotModel robot_;
  const KalmanTuning tuning_;

  float leanRateBias_ = 0, turnRateBias_ = 0; // Of the gyro [rad/s]

  // Measured, without the bias
  bool hasMeasuredLean_ = false;
  float measuredLean_ = 0;     // From vertical [rad]
  float measuredLeanRate_ = 0; // [rad/s]
  float turnRate_ = 0;         // [rad/s]
  float heading_ = 0;          // [rad]

  float filtered_[kStates]{}; // Lean from vertical, speed, lean rate
  float balanceLean_ = 0;     // Lean from vertical at which the robot balances, learned [rad]
  float travelled_ = 0;       // In the filter's scale [m]
};

} // namespace balancio::estimation
