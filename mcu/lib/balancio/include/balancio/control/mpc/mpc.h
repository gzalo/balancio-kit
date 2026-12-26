#pragma once

#include <balancio/control/controller.h>
#include <balancio/control/mpc/solver.h>

namespace balancio::control {

/// Model predictive control: on every sample it plans the next 200 ms with a model of the robot, and sends
/// the first command of the plan. In the simulator it rocks less than the LQR and
/// follows a path better: it sees the corners coming and moves each wheel on its own.
///
/// Around the plan of MpcSolver it makes up for what the model leaves out: the delay of the motors, the
/// friction of the gears and their play.
class Mpc : public Controller {
public:
  Mpc();

  void start() override;
  MotorCommand step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) override;

private:
  MpcSolver solver_;
  float plannedDuties_[MpcSolver::NU]{}; // The last ones, before the corrections
  bool middleOfStage_ = false;           // A stage of the plan lasts two samples
  bool ditherUp_ = false;
};

} // namespace balancio::control
