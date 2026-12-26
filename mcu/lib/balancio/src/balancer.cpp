#include <balancio/balancer.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace balancio {

namespace {
bool canUse(const control::Controller &controller, const state::Estimator &estimator) {
  return !controller.traits().followsPath || estimator.estimatesSpeed();
}
} // namespace

bool Balancer::add(control::Controller &controller, state::Estimator &estimator) {
  for (const Setup &setup : setups_) {
    if (std::strcmp(setup.controller->name(), controller.name()) == 0) return false;
  }
  if (!canUse(controller, estimator) || !add(estimator)) return false;
  setups_.push_back({&controller, &estimator});
  if (setups_.size() == 1) active_ = setups_[0];
  return true;
}

bool Balancer::add(state::Estimator &estimator) {
  for (const state::Estimator *added : estimators_) {
    if (std::strcmp(added->name(), estimator.name()) == 0) return added == &estimator;
  }
  estimators_.push_back(&estimator);
  return true;
}

bool Balancer::use(control::Controller &controller) {
  for (const Setup &setup : setups_) {
    if (setup.controller == &controller) return use(controller, *setup.estimator);
  }
  return false;
}

bool Balancer::use(control::Controller &controller, state::Estimator &estimator) {
  if (!canUse(controller, estimator)) return false;
  active_ = {&controller, &estimator};
  return true;
}

bool Balancer::select(const char *controller, const char *estimator) {
  for (const Setup &setup : setups_) {
    if (std::strcmp(setup.controller->name(), controller) != 0) continue;
    if (!estimator) return use(*setup.controller);
    for (state::Estimator *candidate : estimators_) {
      if (std::strcmp(candidate->name(), estimator) == 0) return use(*setup.controller, *candidate);
    }
  }
  return false;
}

void Balancer::sense(const ImuSample &sample) {
  if (!running_) history_ = CommandHistory{};
  for (state::Estimator *estimator : estimators_) estimator->update(sample, history_, !running_);
}

bool Balancer::canStart() const { return std::fabs(state().leanFromVertical) <= traits().maxStartLean; }

bool Balancer::hasFallen() const { return !(std::fabs(state().leanFromVertical) <= traits().maxLean); }

void Balancer::start() {
  running_ = true;
  history_ = CommandHistory{};
  for (state::Estimator *estimator : estimators_) estimator->start();
  path_.reset(active_.estimator->distanceScale());
  active_.controller->start();
}

MotorCommand Balancer::step() {
  if (traits().followsPath) {
    path_.update(state());
    for (state::Estimator *estimator : estimators_) estimator->adaptBalancePoint(path_.positionError());
  }
  const MotorCommand command = active_.controller->step(state(), path_, history_);
  std::copy_backward(history_.begin(), history_.end() - 1, history_.end());
  history_[0] = command;
  return command;
}

} // namespace balancio
