#pragma once

namespace balancio::estimation {

/// One reading of the IMU, in the robot's own frame: the lean is positive forward and turns are positive to the
/// left. There is one every kSamplePeriod.
struct ImuSample {
  float leanRate;     ///< Gyro about the wheels' axle [rad/s]
  float turnRate;     ///< Gyro about the vertical axis [rad/s]
  float accelUp;      ///< Accelerometer along the body, 1 when the robot stands still upright [g]
  float accelForward; ///< Accelerometer across the body [g]
  float dmpLean;      ///< Lean from vertical, computed inside the MPU6050 by its motion processor (DMP) [rad]
};

} // namespace balancio::estimation
