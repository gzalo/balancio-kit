#pragma once

#include "../controller.h"

namespace balancio {

// In PWM counts of 255 per rad, rad s and rad/s; the BLE tuner and the ESP32's flash use the same.
struct PidGains {
  float kp, ki, kd;

  bool valid() const;
};
constexpr PidGains kDefaultPidGains = {700.0f, 3500.0f, 6.0f};

// Keeps the lean, and is driven by hand: it doesn't know where it is.
class PidController : public Controller {
public:
  struct Command {
    float lean, turn; // Lean to keep [rad] and duty to turn left
  };
  Command command{0, 0};
  PidGains gains = kDefaultPidGains;

  PidController();

  void start() override;
  WheelDuty step(const RobotState &state, const Path &, const DutyHistory &) override;

private:
  bool started_ = false;
  float sum_ = 0, last_ = 0;
};

} // namespace balancio
