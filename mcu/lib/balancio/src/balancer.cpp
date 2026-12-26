#include <balancio/balancer.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace balancio {

namespace {
bool canUse(const control::Controller &controller, const estimation::Estimator &estimator) {
  return !controller.traits().followsPath || estimator.traits().estimatesSpeed;
}
} // namespace

bool Balancer::add(control::Controller &controller, estimation::Estimator &estimator) {
  for (const Setup &setup : setups_) {
    if (std::strcmp(setup.controller->name(), controller.name()) == 0) return false;
  }
  if (!canUse(controller, estimator) || !add(estimator)) return false;
  setups_.push_back({&controller, &estimator});
  if (setups_.size() == 1) active_ = setups_[0];
  return true;
}

bool Balancer::add(estimation::Estimator &estimator) {
  for (const estimation::Estimator *added : estimators_) {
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

bool Balancer::use(control::Controller &controller, estimation::Estimator &estimator) {
  if (!canUse(controller, estimator)) return false;
  active_ = {&controller, &estimator};
  return true;
}

bool Balancer::select(const char *controller, const char *estimator) {
  for (const Setup &setup : setups_) {
    if (std::strcmp(setup.controller->name(), controller) != 0) continue;
    if (!estimator) return use(*setup.controller);
    for (estimation::Estimator *candidate : estimators_) {
      if (std::strcmp(candidate->name(), estimator) == 0) return use(*setup.controller, *candidate);
    }
  }
  return false;
}

void Balancer::sense(const estimation::ImuSample &sample) {
  if (!running_) history_ = control::CommandHistory{};
  for (estimation::Estimator *estimator : estimators_) {
    if (!running_) estimator->learnAtRest(sample);
    estimator->update(sample, history_.back());
  }
}

bool Balancer::canStart() const { return std::fabs(state().leanFromVertical) <= traits().maxStartLean; }

bool Balancer::hasFallen() const { return !(std::fabs(state().leanFromVertical) <= traits().maxLean); }

void Balancer::start() {
  running_ = true;
  history_ = control::CommandHistory{};
  for (estimation::Estimator *estimator : estimators_) estimator->start();
  path_.reset(active_.estimator->traits().distanceScale);
  active_.controller->start();
}

control::MotorCommand Balancer::step() {
  if (traits().followsPath) {
    path_.update(state());
    for (estimation::Estimator *estimator : estimators_) estimator->learnFromPath(path_.positionError());
  }
  const control::MotorCommand command = active_.controller->step(state(), path_, history_);
  std::copy_backward(history_.begin(), history_.end() - 1, history_.end());
  history_[0] = command;
  return command;
}

} // namespace balancio
