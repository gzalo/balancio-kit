// What was measured on the robot and more than one part needs.
#pragma once

#include <cmath>

namespace balancio {

constexpr float kDt = 0.01f; // Of the control loop [s]
constexpr float kWheelRadius = 0.033f; // [m]
constexpr float kDutyPerSpeed = 1.0f / (kWheelRadius * 29.6f); // Measured, wheels off the ground

// Duty lost to the gears' friction, at this speed of the robot and rate of its lean.
inline float gearFriction(float friction, float speed, float leanRate) {
  return friction * std::tanh((speed / kWheelRadius - leanRate) / 0.5f);
}

} // namespace balancio
