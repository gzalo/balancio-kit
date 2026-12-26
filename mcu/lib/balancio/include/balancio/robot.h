#pragma once

#include <balancio/control/lqr.h>
#include <balancio/control/mpc/mpc.h>
#include <balancio/control/pid.h>
#include <balancio/estimation/kalman.h>
#include <balancio/robot_model.h>

namespace balancio {

/// Everything the library's controllers and estimators need to know about one robot. It starts as this
/// Balancio, with the numbers in robot.cpp. For another robot, change what is different:
///
/// @code
///   balancio::Robot robot;
///   robot.wheelRadius = 0.040f; // [m]
///   robot.lqr.lean = 1.1f;
///   balancio::Plugins plugins{robot};
/// @endcode
///
/// The gains don't follow from the measurements: a robot of another size or weight needs new ones too.
///
/// shortcut: the MPC still plans with the masses and sizes of this Balancio, which tools/mpc_codegen.py writes
/// into its code. For another robot, run it with that robot's numbers.
struct Robot : RobotModel {
  Robot();

  control::LqrTuning lqr;
  control::MpcTuning mpc;
  control::PidGains pid; ///< The firmware replaces them with the ones saved over Bluetooth, if any

  estimation::KalmanTuning kalmanFitted; ///< Fitted to real runs with the LQR
  estimation::KalmanTuning kalmanModel;  ///< From the MPC's model of the robot
};

} // namespace balancio
