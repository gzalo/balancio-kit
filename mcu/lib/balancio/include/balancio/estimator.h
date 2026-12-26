#pragma once

#include "types.h"

namespace balancio {

// A state estimator: turns IMU samples and the duties sent into a RobotState. To add one, derive from
// this and list it in plugins.h.
class Estimator {
public:
  explicit Estimator(const char *name) : name_(name) {}
  virtual ~Estimator() = default;

  const char *name() const { return name_; }
  const RobotState &state() const { return state_; }

  // Every sample, also with the motors off. resting: they are off, so a still robot really is still.
  virtual void update(const ImuSample &sample, const DutyHistory &sent, bool resting) = 0;
  // A run starts at the last sample: speed, heading and distance count from zero.
  virtual void start() = 0;
  // How far the robot is ahead of where it should be [m]. A lasting error means it balances elsewhere.
  virtual void correctBalance(float /*ahead*/) {}

  // Controllers that follow a path need the speed.
  virtual bool hasSpeed() const { return true; }
  // Real distance per estimated distance.
  virtual float distanceScale() const { return 1; }

protected:
  RobotState state_;

private:
  const char *name_;
};

} // namespace balancio
