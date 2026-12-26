#include <balancio/control/mpc/mpc.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

namespace balancio::control {

namespace {
// Tuned on simulated robots with the play of the real gears, about 8 degrees each way at the wheel.
constexpr float kFriction = 0.0434f; // Of the gears, as duty
constexpr float kTurnDuty = 0.03f;   // Added to one motor and taken from the other to turn
// Added and subtracted in turn, so that the gears keep crossing their play instead of getting stuck on one
// side of it. Without it the robot rocks more. It makes the motors buzz.
constexpr float kDither = 0.15f;

constexpr int kSamplesPerStage = 2;

Traits mpcTraits() {
  Traits traits;
  traits.computeTime = 0.004;
  return traits;
}

float limit(float duty) { return std::max(-1.0f, std::min(duty, 1.0f)); }
} // namespace

Mpc::Mpc() : Controller("mpc", mpcTraits()) {}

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
    const float lost = gearFriction(kFriction, x[Solver::kSpeed], x[Solver::kLeanRate]);
    const float duties[Solver::NU] = {history[i].left - lost, history[i].right - lost};
    float next[Solver::NX];
    Solver::simulate(x, duties, kSamplePeriod, next);
    std::copy(next, next + Solver::NX, x);
    target.advance();
  }

  // What the plan leaves out, at the time the command acts.
  const float cruise = target.speed * kDutyPerSpeed;
  const float friction = kFriction * std::tanh(target.speed / 0.03f);
  const float turn = kTurnDuty * std::tanh(target.turnRate / 0.2f);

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
  const float extra = friction + (ditherUp_ ? kDither : -kDither);
  return {limit(plannedDuties_[0] + extra - turn), limit(plannedDuties_[1] + extra + turn)};
}

} // namespace balancio::control
