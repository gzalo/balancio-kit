#include <balancio/controllers/lqr.h>

#include <algorithm>
#include <cmath>

#include <balancio/plant.h>

namespace balancio {

namespace {
constexpr float kFriction = 0.0375f; // Half the measured friction, as duty
// position, lean, speed, lean rate, last three duties (the motors answer ~28 ms late)
constexpr float kK[7] = {-0.40329235f, -0.8859027f, -0.96819033f, -0.097649533f, -0.48110979f, 0.095050547f, 0.095145471f};

float wheel(float u) { return std::max(-1.0f, std::min(u + kFriction * std::tanh(u / 0.03f), 1.0f)); }
} // namespace

void LqrController::start() { std::fill(feedback_, feedback_ + 3, 0.0f); }

WheelDuty LqrController::step(const RobotState &state, const Path &path, const DutyHistory &) {
  // The duty that keeps the wheels at the wanted speed; feedback acts on the difference.
  const float cruise = path.speed() * kDutyPerSpeed + kFriction * std::tanh(path.speed() / 0.03f);
  float u = cruise - (kK[0] * path.ahead() + kK[1] * state.lean + kK[2] * (state.speed - path.speed()) +
                      kK[3] * state.leanRate + kK[4] * (feedback_[0] - cruise) + kK[5] * (feedback_[1] - cruise) +
                      kK[6] * (feedback_[2] - cruise));
  u = std::max(-1.0f, std::min(u, 1.0f));
  std::copy_backward(feedback_, feedback_ + 2, feedback_ + 3);
  feedback_[0] = u;
  const float turn = std::max(-0.12f, std::min(-0.16f * (state.heading - path.heading()), 0.12f));
  return {wheel(u - turn), wheel(u + turn)};
}

} // namespace balancio
