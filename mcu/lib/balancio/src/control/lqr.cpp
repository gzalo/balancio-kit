#include <balancio/control/lqr.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

namespace balancio::control {

namespace {
// Duty per unit of each error. They are negative because the duty is minus their sum.
constexpr float kPositionGain = -0.40329235f;
constexpr float kLeanGain = -0.8859027f;
constexpr float kSpeedGain = -0.96819033f;
constexpr float kLeanRateGain = -0.097649533f;
// The motors react about 28 ms late, so the duties on their way count too, newest first.
constexpr float kPastDutyGains[3] = {-0.48110979f, 0.095050547f, 0.095145471f};

constexpr float kHeadingGain = 0.16f;
constexpr float kMaxTurn = 0.12f; // As duty

constexpr float kFriction = 0.0375f; // Half of what was measured, as duty

float limit(float value, float most) { return std::max(-most, std::min(value, most)); }

float addFriction(float duty) { return limit(duty + kFriction * std::tanh(duty / 0.03f), 1.0f); }
} // namespace

void Lqr::start() { std::fill(pastDuties_, pastDuties_ + 3, 0.0f); }

MotorCommand Lqr::step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &) {
  // What it takes to keep the target's speed. The feedback adds to it.
  const float cruise = path.targetSpeed() * kDutyPerSpeed + kFriction * std::tanh(path.targetSpeed() / 0.03f);
  const float duty = limit(cruise - (kPositionGain * path.positionError() + kLeanGain * state.leanFromBalance +
                                     kSpeedGain * (state.speed - path.targetSpeed()) + kLeanRateGain * state.leanRate +
                                     kPastDutyGains[0] * (pastDuties_[0] - cruise) +
                                     kPastDutyGains[1] * (pastDuties_[1] - cruise) +
                                     kPastDutyGains[2] * (pastDuties_[2] - cruise)),
                           1.0f);
  std::copy_backward(pastDuties_, pastDuties_ + 2, pastDuties_ + 3);
  pastDuties_[0] = duty;

  const float turn = limit(-kHeadingGain * (state.heading - path.targetHeading()), kMaxTurn);
  return {addFriction(duty - turn), addFriction(duty + turn)};
}

} // namespace balancio::control
