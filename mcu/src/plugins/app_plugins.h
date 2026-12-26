#pragma once

#include <balancio/plugins.h>

/// The controllers and estimators of this robot: the library's, and your own.
///
/// Put yours in this folder and add them here. The firmware and the simulator both use this list, so they
/// appear in the serial menu and in the comparisons, and the library stays as it is:
///
/// @code
///   #include "my_controller.h"
///
///   struct AppPlugins : balancio::Plugins {
///     MyController mine;
///
///     AppPlugins() { balancer.add(mine, kalmanFitted); } // With the estimator it works best with
///   };
/// @endcode
///
/// For a robot with other numbers, change them here too:
///
/// @code
///   inline balancio::Robot myRobot() {
///     balancio::Robot robot; // This Balancio
///     robot.wheelRadius = 0.040f;
///     return robot;
///   }
///
///   struct AppPlugins : balancio::Plugins {
///     AppPlugins() : Plugins(myRobot()) {}
///   };
/// @endcode
struct AppPlugins : balancio::Plugins {};
