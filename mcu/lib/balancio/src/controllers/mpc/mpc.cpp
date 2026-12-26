#include <balancio/controllers/mpc/mpc.h>

#include <algorithm>
#include <cmath>

#include <balancio/plant.h>

namespace balancio {

namespace {
// Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
constexpr float kFriction = 0.0434f; // Of the gears, as duty
constexpr float kDither = 0.15f;     // Added and subtracted in turn, so the gears cross their play
constexpr float kTurnDuty = 0.03f;   // Added to one wheel and taken from the other to turn

Rules mpcRules() {
  Rules rules;
  rules.computeTime = 0.004;
  return rules;
}

float limit(float duty) { return std::max(-1.0f, std::min(duty, 1.0f)); }
} // namespace

MpcController::MpcController() : Controller("mpc", mpcRules()) {}

void MpcController::start() {
  solver_.reset();
  feedback_[0] = feedback_[1] = 0;
  halfStage_ = dither_ = false;
}

WheelDuty MpcController::step(const RobotState &state, const Path &path, const DutyHistory &sent) {
  // The duty chosen now acts kMotorDelay samples later: predict the state until then with the duties on
  // their way.
  float x[MpcSolver::NX] = {path.ahead(), state.lean, state.heading, state.speed, state.leanRate, state.turnRate};
  Path::Preview wanted = path.preview();
  for (int i = kMotorDelay - 1; i >= 0; --i) {
    const float lost = gearFriction(kFriction, x[3], x[4]);
    const float u[2] = {sent[i].left - lost, sent[i].right - lost};
    float next[MpcSolver::NX];
    MpcSolver::simulate(x, u, kDt, next);
    std::copy(next, next + MpcSolver::NX, x);
    wanted.advance();
  }
  const float turning = kTurnDuty * std::tanh(wanted.turnRate / 0.2f);
  const float cruise = wanted.speed * kDutyPerSpeed;
  const float moving = kFriction * std::tanh(wanted.speed / 0.03f);
  float ref[MpcSolver::N + 1][MpcSolver::NX]{};
  for (auto &stage : ref) {
    stage[0] = wanted.distance;
    stage[2] = wanted.heading;
    stage[3] = wanted.speed;
    stage[5] = wanted.turnRate;
    for (int i = 0; i < 2; ++i) wanted.advance(); // 2 samples per stage
  }
  const float *u = solver_.solve(x, ref, feedback_, cruise);
  std::copy(u, u + 2, feedback_);
  halfStage_ = !halfStage_;
  if (!halfStage_) solver_.shift();
  dither_ = !dither_;
  const float extra = moving + (dither_ ? kDither : -kDither);
  return {limit(u[0] + extra - turning), limit(u[1] + extra + turning)};
}

} // namespace balancio
