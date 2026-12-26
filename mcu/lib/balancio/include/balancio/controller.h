#pragma once

#include "path.h"
#include "types.h"

namespace balancio {

// How to run a controller.
struct Rules {
  float startTilt = 0.20f, fallTilt = 0.60f; // It starts below the first and stops above the second [rad]
  bool followsPath = true;                   // Or is driven by hand
  bool resumesAfterFall = false;             // Once upright again, without the button
  double computeTime = 0;                     // Of a step on the ESP32, for the simulator [s]
};

// A controller: turns a RobotState into duties. To add one, derive from this and list it in plugins.h.
class Controller {
public:
  explicit Controller(const char *name, Rules rules = Rules()) : name_(name), rules_(rules) {}
  virtual ~Controller() = default;

  const char *name() const { return name_; }
  const Rules &rules() const { return rules_; }

  // Before a run.
  virtual void start() = 0;
  // Every sample of a run. sent: the duties before this one.
  virtual WheelDuty step(const RobotState &state, const Path &path, const DutyHistory &sent) = 0;

private:
  const char *name_;
  Rules rules_;
};

} // namespace balancio
