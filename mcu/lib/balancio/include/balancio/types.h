// The values that estimators, controllers and the board exchange. Everything is in the robot's own
// frame: lean, speed and duty are positive forward, headings and turns positive to the left.
#pragma once

#include <array>

namespace balancio {

struct ImuSample {
  float leanRate, turnRate;       // Gyro, about the axle and the vertical axis [rad/s]
  float accelUp, accelForward;    // Accelerometer [g]
  float dmpLean;                  // From vertical, by the MPU6050's own filter [rad]
};

// Of each motor, -1 to 1.
struct WheelDuty {
  float left, right;
};

// The motors answer this many samples late.
constexpr int kMotorDelay = 3;
// The last duties sent, newest first. The last one acts on the wheels now.
using DutyHistory = std::array<WheelDuty, kMotorDelay + 1>;

struct RobotState {
  float tilt = 0;      // From vertical [rad]
  float lean = 0;      // From where the robot balances [rad]
  float leanRate = 0;  // [rad/s]
  float speed = 0;     // As the motor model sees it: times Estimator::distanceScale() for the real one [m/s]
  float heading = 0;   // Since the start of the run [rad]
  float turnRate = 0;  // [rad/s]
  float travelled = 0; // Really, since the start of the run [m]
};

} // namespace balancio
