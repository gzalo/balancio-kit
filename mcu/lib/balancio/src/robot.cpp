#include <balancio/robot.h>

#include "control/mpc/weights.h"

namespace balancio {

// Measured and tuned with the batteries at 7.6 V.
Robot::Robot() {
  wheelRadius = 0.033f;
  noLoadSpeed = 29.6f;

  // Fitted to one robot.
  lqr.position = 0.40329235f;
  lqr.lean = 0.8859027f;
  lqr.speed = 0.96819033f;
  lqr.leanRate = 0.097649533f;
  lqr.pastDuties[0] = 0.48110979f;
  lqr.pastDuties[1] = -0.095050547f;
  lqr.pastDuties[2] = -0.095145471f;
  lqr.heading = 0.16f;
  lqr.maxTurn = 0.12f;
  lqr.friction = 0.0375f; // Half of what was measured

  // Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
  mpc.friction = 0.0434f;
  mpc.turnDuty = 0.03f;
  mpc.dither = 0.15f;

  pid = {700.0f, 3500.0f, 6.0f};

  kalmanFitted.friction = 0.075f;
  kalmanFitted.initialBalanceLean = 0.0149f;
  kalmanFitted.maxBalanceLean = 0.07f;
  kalmanFitted.balanceAdaptation = 0.02f;
  kalmanFitted.modelIsRelative = false;
  kalmanFitted.distanceScale = 0.79f; // 0.87 m measured for 1.10 m estimated, once
  kalmanFitted.gains = {
      {{1.0028304f, 0.014338716f, 0.009536366f},
       {-0.0057498537f, 0.79047128f, 0.0068807498f},
       {0.55352525f, 2.7093267f, 0.91342265f}},
      {-0.014006058f, 0.20466766f, -2.6464703f},
      {{0.033442238f, 0.0010295734f}, {0.016370173f, 0.0083645761f}, {0.0041182937f, 0.96377251f}}};

  // Tuned like the MPC.
  kalmanModel.friction = 0.0434f;
  kalmanModel.initialBalanceLean = 0.07f;
  kalmanModel.maxBalanceLean = 0.16f;
  kalmanModel.balanceAdaptation = 0.005f;
  kalmanModel.modelIsRelative = true;
  kalmanModel.distanceScale = 0.60f; // From the simulated robots
  kalmanModel.gains = control::mpc_weights::kKalman;
}

} // namespace balancio
