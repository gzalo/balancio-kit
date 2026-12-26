#pragma once

#include <balancio/control/controller.h>

namespace balancio::control {

/// In PWM counts, of 255 at full duty, per rad, per rad s and per rad/s of lean. The Bluetooth tuner sends
/// them and the ESP32 stores them like this.
struct PidGains {
  float kp, ki, kd;

  /// Whether they are safe to try: finite, not negative and not absurdly large.
  bool valid() const;
};
constexpr PidGains kDefaultPidGains = {700.0f, 3500.0f, 6.0f};

/// Keeps the robot at a given lean. It doesn't know its position or speed, so it drifts, and falls if the
/// robot doesn't balance near vertical. It is the one to drive by hand and to tune over Bluetooth.
class Pid : public Controller {
public:
  /// What the driver asks for.
  struct DriveCommand {
    float lean; ///< To speed up, forward is positive [rad]
    float turn; ///< Duty taken from the left motor and added to the right one: positive turns left
  };

  DriveCommand driveCommand{0, 0}; ///< Set it at any time; {0, 0} stands
  PidGains gains = kDefaultPidGains; ///< Set them at any time

  Pid();

  void start() override;
  MotorCommand step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) override;

private:
  bool hasLastLean_ = false;
  float lastLean_ = 0; // [rad]
  float integral_ = 0; // As duty
};

} // namespace balancio::control
