#pragma once

#include <balancio/guidance/tracker.h>
#include <balancio/control/command.h>
#include <balancio/robot_model.h>
#include <balancio/robot_state.h>

#include <array>

namespace balancio::control {

/// The last commands sent, newest first. The last element, back(), is the one acting on the wheels now.
using CommandHistory = std::array<MotorCommand, kMotorDelaySamples + 1>;

/// What the program that runs a controller has to know about it. The defaults suit one that follows a path.
struct Traits {
  float maxStartLean = 0.20f;    ///< It can't start leaning more than this from vertical [rad]
  float maxLean = 0.60f;         ///< Beyond this the robot has fallen, and the motors stop [rad]
  bool followsPath = true;       ///< It keeps to the guidance::Tracker. If not, someone drives it by hand.
  bool resumesAfterFall = false; ///< It goes on once someone lifts the robot up, without a press of the button
  double computeTime = 0;        ///< Of step() on the ESP32. The simulator adds this delay [s]
};

/// Decides what the motors do.
///
/// To add one: derive from this class, write start() and step(), and
/// give it to Balancer::add().
class Controller {
public:
  /// @param name  To choose it by. It must outlive the controller, so use a string literal.
  explicit Controller(const char *name, Traits traits = Traits())
      : name_(name), traits_(traits) {}
  virtual ~Controller() = default;

  const char *name() const { return name_; }
  const Traits &traits() const { return traits_; }

  /// Forgets the last run. Called before the first step() of each one.
  virtual void start() = 0;

  /// Decides the next command. Called on every sample of a run, so it has less than kSamplePeriod.
  /// @param state    From the estimator, at this sample
  /// @param path     Where the robot should be. Only for controllers with Traits::followsPath.
  /// @param history  The commands sent before this one
  virtual MotorCommand step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) = 0;

private:
  const char *name_;
  Traits traits_;
};

} // namespace balancio::control
