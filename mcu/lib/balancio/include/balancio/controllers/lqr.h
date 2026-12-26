#pragma once

#include "../controller.h"

namespace balancio {

// Linear state feedback, fitted to this robot at 7.6 V. It holds the heading on its own, slowly.
class LqrController : public Controller {
public:
  LqrController() : Controller("lqr") {}

  void start() override;
  WheelDuty step(const RobotState &state, const Path &path, const DutyHistory &) override;

private:
  float feedback_[3]{}; // Duties before turning and friction, newest first
};

} // namespace balancio
