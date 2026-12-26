#pragma once

#include <cmath>

/// @file
/// What more than one estimator or controller needs to know about the robot.

namespace balancio {

/// Of the control loop [s]. The gains of every estimator and controller are for this one.
constexpr float kSamplePeriod = 0.01f;

/// The motors react to a command this many samples after it is sent.
constexpr int kMotorDelaySamples = 3;

/// Facts measured on the robot. balancio::Robot has their values.
struct RobotModel {
  float wheelRadius; ///< [m]
  float noLoadSpeed; ///< Of the free wheels at full duty [rad/s]

  /// Duty that keeps the free wheels at 1 m/s, without friction.
  float dutyPerSpeed() const { return 1.0f / (wheelRadius * noLoadSpeed); }

  /// The duty that gear friction takes away, against the direction in which the wheels turn.
  /// @param friction  Of the gears while they turn, as duty
  /// @param speed     Of the robot [m/s]
  /// @param leanRate  [rad/s]
  float gearFriction(float friction, float speed, float leanRate) const {
    const float wheelSpeed = speed / wheelRadius - leanRate; // Relative to the body, which holds the motors
    return friction * std::tanh(wheelSpeed / 0.5f);          // Smooth, so that it doesn't jump at rest
  }
};

} // namespace balancio
