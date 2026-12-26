#pragma once

#include "../estimator.h"
#include "../plant.h"

namespace balancio {

// The lean of the MPU6050's own filter, as it comes. It doesn't know the speed.
class DmpEstimator : public Estimator {
public:
  DmpEstimator() : Estimator("dmp") {}

  void update(const ImuSample &sample, const DutyHistory &, bool) override {
    state_.tilt = state_.lean = sample.dmpLean;
    state_.leanRate = sample.leanRate;
    state_.turnRate = sample.turnRate;
    state_.heading += sample.turnRate * kDt;
  }
  void start() override { state_.heading = 0; }
  bool hasSpeed() const override { return false; }
};

} // namespace balancio
