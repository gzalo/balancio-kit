#pragma once

#include <balancio/balancer.h>
#include <balancio/control/lqr.h>
#include <balancio/control/mpc/mpc.h>
#include <balancio/control/pid.h>
#include <balancio/state/dmp.h>
#include <balancio/state/kalman.h>

namespace balancio {

/// The controllers and estimators that come with the library, added to a balancer.
///
/// To add your own without changing the library, derive from this and call balancer.add() in the constructor.
struct Plugins {
  control::Lqr lqr;
  control::Mpc mpc;
  control::Pid pid;

  state::Kalman kalmanFitted{"kalman-fitted", state::kFittedKalman};
  state::Kalman kalmanModel{"kalman-model", state::kModelKalman};
  state::Dmp dmp;

  Balancer balancer;

  Plugins() {
    balancer.add(lqr, kalmanFitted); // The default
    balancer.add(mpc, kalmanModel);
    balancer.add(pid, dmp);
  }
  Plugins(const Plugins &) = delete; // The balancer points to the others
  Plugins &operator=(const Plugins &) = delete;
};

} // namespace balancio
