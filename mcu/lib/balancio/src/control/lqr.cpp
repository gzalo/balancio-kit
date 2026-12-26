#include <balancio/control/lqr.h>

#include <algorithm>
#include <cmath>

namespace balancio::control {

namespace {
float limit(float value, float most) { return std::max(-most, std::min(value, most)); }
} // namespace

float Lqr::addFriction(float duty) const { return limit(duty + tuning_.friction * std::tanh(duty / 0.03f), 1.0f); }

void Lqr::start() { std::fill(pastDuties_, pastDuties_ + 3, 0.0f); }

MotorCommand Lqr::step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &) {
  // What it takes to keep the target's speed. The feedback adds to it.
  const float cruise =
      path.targetSpeed() * robot_.dutyPerSpeed() + tuning_.friction * std::tanh(path.targetSpeed() / 0.03f);
  const float duty = limit(cruise + (tuning_.position * path.positionError() + tuning_.lean * state.leanFromBalance +
                                     tuning_.speed * (state.speed - path.targetSpeed()) +
                                     tuning_.leanRate * state.leanRate +
                                     tuning_.pastDuties[0] * (pastDuties_[0] - cruise) +
                                     tuning_.pastDuties[1] * (pastDuties_[1] - cruise) +
                                     tuning_.pastDuties[2] * (pastDuties_[2] - cruise)),
                           1.0f);
  std::copy_backward(pastDuties_, pastDuties_ + 2, pastDuties_ + 3);
  pastDuties_[0] = duty;

  const float turn = limit(-tuning_.heading * (state.heading - path.targetHeading()), tuning_.maxTurn);
  return {addFriction(duty - turn), addFriction(duty + turn)};
}

} // namespace balancio::control
