#pragma once

#include <balancio/balancer.h>
#include <balancio/control/lqr.h>
#include <balancio/control/mpc/mpc.h>
#include <balancio/control/pid.h>
#include <balancio/estimation/dmp.h>
#include <balancio/estimation/kalman.h>
#include <balancio/robot.h>

namespace balancio {

/// The controllers and estimators that come with the library, added to a balancer.
///
/// To add your own without changing the library, derive from this and call balancer.add() in the constructor.
struct Plugins {
  control::Lqr lqr;
  control::Mpc mpc;
  control::Pid pid;

  estimation::Kalman kalmanFitted;
  estimation::Kalman kalmanModel;
  estimation::Dmp dmp;

  Balancer balancer;

  /// @param robot  Its numbers. They are copied.
  explicit Plugins(const Robot &robot = Robot())
      : lqr(robot, robot.lqr), mpc(robot, robot.mpc), pid(robot.pid),
        kalmanFitted("kalman-fitted", robot, robot.kalmanFitted),
        kalmanModel("kalman-model", robot, robot.kalmanModel) {
    balancer.add(lqr, kalmanFitted); // The default
    balancer.add(mpc, kalmanModel);
    balancer.add(pid, dmp);
  }
  Plugins(const Plugins &) = delete; // The balancer points to the others
  Plugins &operator=(const Plugins &) = delete;
};

} // namespace balancio
