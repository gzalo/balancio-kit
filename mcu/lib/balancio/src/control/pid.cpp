#include <balancio/control/pid.h>

#include <algorithm>
#include <cmath>

namespace balancio::control {

namespace {
// Not the real 10 ms: the gains were tuned with a library that was told 5 ms, and this keeps their meaning.
constexpr float kNominalPeriod = 0.005f; // [s]
constexpr float kPwmCounts = 255;        // At full duty

Traits pidTraits() {
  Traits traits;
  traits.maxStartLean = traits.maxLean;
  traits.followsPath = false;
  traits.resumesAfterFall = true;
  return traits;
}

float limit(float duty) { return std::max(-1.0f, std::min(duty, 1.0f)); }
} // namespace

bool PidGains::valid() const {
  return std::isfinite(kp) && kp > 0 && kp <= 5000 && std::isfinite(ki) && ki >= 0 && ki <= 50000 &&
         std::isfinite(kd) && kd >= 0 && kd <= 100;
}

Pid::Pid(const PidGains &initialGains) : Controller("pid", pidTraits()), gains(initialGains) {}

void Pid::start() {
  hasLastLean_ = false;
  integral_ = 0;
}

MotorCommand Pid::step(const RobotState &state, const guidance::Tracker &, const CommandHistory &) {
  const float lean = state.leanFromBalance;
  const float leanChange = hasLastLean_ ? lean - lastLean_ : 0;
  lastLean_ = lean;
  hasLastLean_ = true;

  // Leaning too far forward takes a forward duty: the wheels move under the body.
  const float error = lean - driveCommand.lean;
  integral_ = limit(integral_ + gains.ki / kPwmCounts * kNominalPeriod * error);
  const float duty =
      limit(gains.kp / kPwmCounts * error + integral_ + gains.kd / kPwmCounts / kNominalPeriod * leanChange);
  return {limit(duty - driveCommand.turn), limit(duty + driveCommand.turn)};
}

} // namespace balancio::control
