#pragma once

namespace balancio::control {

/// How hard to drive each motor: the PWM duty, from -1 (full backward) to 1 (full forward).
struct MotorCommand {
  float left;
  float right;
};

} // namespace balancio::control
