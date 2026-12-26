#pragma once

#include <array>

/// @file
/// The values that the board, the estimators and the controllers exchange.
///
/// They all use the robot's own frame: lean, speed and motor commands are positive forward, headings and
/// turns are positive to the left. The board library converts from and to its wiring.

namespace balancio {

/// One reading of the IMU. There is one every kSamplePeriod.
struct ImuSample {
  float leanRate;     ///< Gyro about the wheels' axle [rad/s]
  float turnRate;     ///< Gyro about the vertical axis [rad/s]
  float accelUp;      ///< Accelerometer along the body, 1 when the robot stands still upright [g]
  float accelForward; ///< Accelerometer across the body [g]
  float dmpLean;      ///< Lean from vertical, computed inside the MPU6050 by its motion processor (DMP) [rad]
};

/// How hard to drive each motor: the PWM duty, from -1 (full backward) to 1 (full forward).
struct MotorCommand {
  float left;
  float right;
};

/// The motors react to a command this many samples after it is sent.
constexpr int kMotorDelaySamples = 3;

/// The last commands sent, newest first. The last element, back(), is the one acting on the wheels now.
using CommandHistory = std::array<MotorCommand, kMotorDelaySamples + 1>;

/// What an estimator knows about the robot.
struct RobotState {
  float leanFromVertical = 0; ///< To tell whether it is falling [rad]
  /// To balance: 0 is where the robot would stay up by itself, which is not quite vertical because its
  /// weight is off-center [rad]
  float leanFromBalance = 0;
  float leanRate = 0;  ///< [rad/s]
  float speed = 0;     ///< In the estimator's own scale, see Estimator::distanceScale() [m/s]
  float heading = 0;   ///< From the start of the run [rad]
  float turnRate = 0;  ///< [rad/s]
  float travelled = 0; ///< Real distance from the start of the run, backward counts as negative [m]
};

} // namespace balancio
