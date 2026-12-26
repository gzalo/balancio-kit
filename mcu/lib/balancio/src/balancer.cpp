#include <balancio/balancer.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace balancio {

bool Balancer::select(const char *controller, const char *estimator) {
  for (Setup setup : setups_) {
    if (std::strcmp(setup.controller->name(), controller) != 0) continue;
    if (estimator) {
      setup.estimator = nullptr;
      for (Estimator *e : estimators_)
        if (std::strcmp(e->name(), estimator) == 0) setup.estimator = e;
    }
    if (!setup.estimator || (setup.controller->rules().followsPath && !setup.estimator->hasSpeed())) return false;
    used_ = setup;
    return true;
  }
  return false;
}

void Balancer::sense(const ImuSample &sample, bool resting) {
  if (resting) sent_ = DutyHistory{};
  for (Estimator *e : estimators_) e->update(sample, sent_, resting);
}

bool Balancer::upright(bool running) const {
  return std::fabs(state().tilt) <= (running ? rules().fallTilt : rules().startTilt);
}

void Balancer::start() {
  sent_ = DutyHistory{};
  for (Estimator *e : estimators_) e->start();
  path_.start(used_.estimator->distanceScale());
  used_.controller->start();
}

WheelDuty Balancer::step() {
  if (rules().followsPath) {
    path_.update(state());
    for (Estimator *e : estimators_) e->correctBalance(path_.ahead());
  }
  const WheelDuty duty = used_.controller->step(state(), path_, sent_);
  std::copy_backward(sent_.begin(), sent_.end() - 1, sent_.end());
  sent_[0] = duty;
  return duty;
}

} // namespace balancio
