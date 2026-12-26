#pragma once

#include <balancio/estimation/estimator.h>
#include <balancio/robot_model.h>

namespace balancio::estimation {

/// Passes on the lean computed inside the MPU6050. It doesn't know the speed, or that the robot may not
/// balance at vertical, so it only suits the PID.
class Dmp : public Estimator {
public:
  Dmp() : Estimator("dmp", {false}) {} // No speed

  void start() override { state_.heading = 0; }

  void update(const ImuSample &sample, const control::MotorCommand &) override {
    state_.leanFromVertical = state_.leanFromBalance = sample.dmpLean;
    state_.leanRate = sample.leanRate;
    state_.turnRate = sample.turnRate;
    state_.heading += sample.turnRate * kSamplePeriod;
  }

  RobotState state() const override { return state_; }

private:
  RobotState state_;
};

} // namespace balancio::estimation
