#include <balancio/control/mpc/mpc.h>

#include <algorithm>
#include <cmath>

namespace balancio::control {

namespace {
constexpr int kSamplesPerStage = 2;

Traits mpcTraits() {
  Traits traits;
  traits.computeTime = 0.004;
  return traits;
}

float limit(float duty) { return std::max(-1.0f, std::min(duty, 1.0f)); }
} // namespace

Mpc::Mpc(const RobotModel &robot, const MpcTuning &tuning)
    : Controller("mpc", mpcTraits()), robot_(robot), tuning_(tuning) {}

void Mpc::start() {
  solver_.reset();
  std::fill(plannedDuties_, plannedDuties_ + MpcSolver::NU, 0.0f);
  middleOfStage_ = ditherUp_ = false;
}

MotorCommand Mpc::step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) {
  using Solver = MpcSolver;

  // The motors will react to this command kMotorDelaySamples from now. Plan from the state at that time,
  // which the commands already on their way decide.
  float x[Solver::NX];
  x[Solver::kPosition] = path.positionError(); // Position 0 is where the target is now
  x[Solver::kLean] = state.leanFromBalance;
  x[Solver::kHeading] = state.heading;
  x[Solver::kSpeed] = state.speed;
  x[Solver::kLeanRate] = state.leanRate;
  x[Solver::kTurnRate] = state.turnRate;
  guidance::Tracker::Lookahead target = path.lookAhead();
  for (int i = kMotorDelaySamples - 1; i >= 0; --i) {
    const float lost = robot_.gearFriction(tuning_.friction, x[Solver::kSpeed], x[Solver::kLeanRate]);
    const float duties[Solver::NU] = {history[i].left - lost, history[i].right - lost};
    float next[Solver::NX];
    Solver::simulate(x, duties, kSamplePeriod, next);
    std::copy(next, next + Solver::NX, x);
    target.advance();
  }

  // What the plan leaves out, at the time the command acts.
  const float cruise = target.speed * robot_.dutyPerSpeed();
  const float friction = tuning_.friction * std::tanh(target.speed / 0.03f);
  const float turn = tuning_.turnDuty * std::tanh(target.turnRate / 0.2f);

  float reference[Solver::N + 1][Solver::NX]{}; // Upright and not rocking, so lean and lean rate stay 0
  for (auto &stage : reference) {
    stage[Solver::kPosition] = target.distance;
    stage[Solver::kHeading] = target.heading;
    stage[Solver::kSpeed] = target.speed;
    stage[Solver::kTurnRate] = target.turnRate;
    for (int i = 0; i < kSamplesPerStage; ++i) target.advance();
  }

  const float *duties = solver_.solve(x, reference, plannedDuties_, cruise);
  std::copy(duties, duties + Solver::NU, plannedDuties_);
  middleOfStage_ = !middleOfStage_;
  if (!middleOfStage_) solver_.shift();

  ditherUp_ = !ditherUp_;
  const float extra = friction + (ditherUp_ ? tuning_.dither : -tuning_.dither);
  return {limit(plannedDuties_[0] + extra - turn), limit(plannedDuties_[1] + extra + turn)};
}

} // namespace balancio::control
