#pragma once

#include "../../controller.h"
#include "solver.h"

namespace balancio {

// The nonlinear MPC of solver.h: it looks 200 ms ahead along the path and decides each wheel's duty.
class MpcController : public Controller {
public:
  MpcController();

  void start() override;
  WheelDuty step(const RobotState &state, const Path &path, const DutyHistory &sent) override;

private:
  MpcSolver solver_;
  float feedback_[2]{}; // Last duties of the solver
  bool halfStage_ = false, dither_ = false;
};

} // namespace balancio
