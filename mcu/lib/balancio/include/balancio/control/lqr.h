#pragma once

#include <balancio/control/controller.h>

namespace balancio::control {

/// Linear quadratic regulator: each command is a fixed weighted sum of the errors in position, lean, speed
/// and lean rate. Simple and fast, and in the simulator it takes
/// stronger pushes than the MPC.
///
/// It drives both wheels alike to balance, and corrects the heading separately. The gains were fitted to
/// one robot with its batteries at 7.6 V.
class Lqr : public Controller {
public:
  Lqr() : Controller("lqr") {}

  void start() override;
  MotorCommand step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) override;

private:
  float pastDuties_[3]{}; // Newest first, before turning and friction are added
};

} // namespace balancio::control
