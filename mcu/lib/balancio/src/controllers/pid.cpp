#include <balancio/controllers/pid.h>

#include <algorithm>
#include <cmath>

namespace balancio {

namespace {
// The gains were tuned with PID_v1 set to 5 ms, though it ran every 10: keep their meaning.
constexpr float kPeriod = 0.005f;

Rules pidRules() {
  Rules rules;
  rules.startTilt = rules.fallTilt;
  rules.followsPath = false;
  rules.resumesAfterFall = true;
  return rules;
}

float limit(float duty) { return std::max(-1.0f, std::min(duty, 1.0f)); }
} // namespace

bool PidGains::valid() const {
  return std::isfinite(kp) && kp > 0 && kp <= 5000 && std::isfinite(ki) && ki >= 0 && ki <= 50000 &&
         std::isfinite(kd) && kd >= 0 && kd <= 100;
}

PidController::PidController() : Controller("pid", pidRules()) {}

void PidController::start() { started_ = false; }

WheelDuty PidController::step(const RobotState &state, const Path &, const DutyHistory &) {
  if (!started_) {
    started_ = true;
    sum_ = 0;
    last_ = state.lean;
  }
  const float error = state.lean - command.lean;
  sum_ = limit(sum_ + gains.ki / 255 * kPeriod * error);
  const float u = limit(gains.kp / 255 * error + sum_ + gains.kd / 255 / kPeriod * (state.lean - last_));
  last_ = state.lean;
  return {limit(u - command.turn), limit(u + command.turn)};
}

} // namespace balancio
