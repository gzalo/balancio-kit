// Every controller and estimator there is. A new one listed here is in the firmware and the simulator.
#pragma once

#include "balancer.h"
#include "controllers/lqr.h"
#include "controllers/mpc/mpc.h"
#include "controllers/pid.h"
#include "estimators/dmp.h"
#include "estimators/kalman.h"

namespace balancio {

struct Plugins {
  LqrController lqr;
  MpcController mpc;
  PidController pid;

  KalmanEstimator fitted{"kalman-fitted", kFittedKalman};
  KalmanEstimator model{"kalman-model", kModelKalman};
  DmpEstimator dmp;

  Balancer balancer{{{&lqr, &fitted}, {&mpc, &model}, {&pid, &dmp}}, {&fitted, &model, &dmp}};

  Plugins() = default;
  Plugins(const Plugins &) = delete; // The balancer points into it.
};

} // namespace balancio
