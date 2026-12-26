#pragma once

#include <utility>
#include <vector>

#include "controller.h"
#include "estimator.h"
#include "path.h"

namespace balancio {

// Balances with one controller and one estimator out of those it is given:
//
//   every sample: sense(), and during a run step()
//   before a run: select(), start()
//
// All the estimators run all the time, so the others can be compared with the one in use.
class Balancer {
public:
  struct Setup {
    Controller *controller;
    Estimator *estimator; // Its usual one
  };

  // The first setup is the default.
  Balancer(std::vector<Setup> setups, std::vector<Estimator *> estimators)
      : setups_(std::move(setups)), estimators_(std::move(estimators)), used_(setups_[0]) {}

  // By name; with the controller's usual estimator unless told otherwise. False, and no change, if there is
  // no such name or the estimator doesn't give what the controller needs. Not during a run.
  bool select(const char *controller, const char *estimator = nullptr);

  const std::vector<Setup> &setups() const { return setups_; }
  const std::vector<Estimator *> &estimators() const { return estimators_; }
  const Controller &controller() const { return *used_.controller; }
  const Estimator &estimator() const { return *used_.estimator; }
  const RobotState &state() const { return used_.estimator->state(); }
  const Rules &rules() const { return used_.controller->rules(); }
  Path &path() { return path_; }

  // Every IMU sample. resting: the motors are off.
  void sense(const ImuSample &sample, bool resting);

  // Whether it may start, or go on if it is running.
  bool upright(bool running) const;

  // After sense(), on the sample that starts a run.
  void start();

  // After sense(), on every sample of a run.
  WheelDuty step();

private:
  std::vector<Setup> setups_;
  std::vector<Estimator *> estimators_;
  Setup used_;
  Path path_;
  DutyHistory sent_{};
};

} // namespace balancio
