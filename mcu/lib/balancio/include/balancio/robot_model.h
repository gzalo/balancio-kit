#pragma once

#include <cmath>

/// @file
/// Facts measured on the robot that more than one estimator or controller needs.

namespace balancio {

constexpr float kSamplePeriod = 0.01f; ///< Of the control loop [s]
constexpr float kWheelRadius = 0.033f; ///< [m]

/// Duty that keeps the free wheels at 1 m/s, without friction. They turn at 29.6 rad/s at full duty.
constexpr float kDutyPerSpeed = 1.0f / (kWheelRadius * 29.6f);

/// The duty that gear friction takes away, against the direction in which the wheels turn.
/// @param friction  Of the gears while they turn, as duty
/// @param speed     Of the robot [m/s]
/// @param leanRate  [rad/s]
inline float gearFriction(float friction, float speed, float leanRate) {
  const float wheelSpeed = speed / kWheelRadius - leanRate; // Relative to the body, which holds the motors
  return friction * std::tanh(wheelSpeed / 0.5f);           // Smooth, so that it doesn't jump at rest
}

} // namespace balancio
