#pragma once

namespace balancio {

/// What an estimator knows about the robot. Lean and speed are positive forward, heading and turns to the left.
struct RobotState {
  float leanFromVertical = 0; ///< To tell whether it is falling [rad]
  /// To balance: 0 is where the robot would stay up by itself, which is not quite vertical because its
  /// weight is off-center [rad]
  float leanFromBalance = 0;
  float leanRate = 0;  ///< [rad/s]
  float speed = 0;     ///< In the estimator's own scale, see estimation::Traits [m/s]
  float heading = 0;   ///< From the start of the run [rad]
  float turnRate = 0;  ///< [rad/s]
  float travelled = 0; ///< Real distance from the start of the run, backward counts as negative [m]
};

} // namespace balancio
