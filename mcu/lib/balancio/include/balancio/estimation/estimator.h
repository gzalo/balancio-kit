#pragma once

#include <balancio/control/command.h>
#include <balancio/estimation/sample.h>
#include <balancio/robot_state.h>

namespace balancio::estimation {

/// What the program that uses an estimator has to know about it.
struct Traits {
  bool estimatesSpeed = true; ///< Controllers that follow a path need it
  float distanceScale = 1;    ///< Real distance per estimated distance. Multiply RobotState::speed by it.
};

/// Works out the robot's state from the IMU samples and the commands sent to the motors.
///
/// To add one: derive from this class, write start(), update() and state(), and give it to Balancer::add().
/// On every sample the balancer calls, in this order:
///
/// | With the motors off     | In a run                                                   |
/// |-------------------------|------------------------------------------------------------|
/// | learnAtRest(), update() | update(), and learnFromPath() if the controller follows one |
class Estimator {
public:
  /// @param name  To choose it by. It must outlive the estimator, so use a string literal.
  explicit Estimator(const char *name, Traits traits = Traits()) : name_(name), traits_(traits) {}
  virtual ~Estimator() = default;

  const char *name() const { return name_; }
  const Traits &traits() const { return traits_; }

  /// Starts a run at the last sample: heading and distance count from here, and the robot is at rest.
  virtual void start() = 0;

  /// Takes one IMU sample. Called on every one, also with the motors off.
  /// @param acting  The command that drove the wheels since the last sample, sent kMotorDelaySamples before it
  virtual void update(const ImuSample &sample, const control::MotorCommand &acting) = 0;

  /// The state at the last sample.
  virtual RobotState state() const = 0;

  /// @name Learning. Optional: these do nothing by default.
  /// @{

  /// The motors are off, so the robot may be standing still: a chance to learn the bias of the gyro.
  /// Someone may also be carrying it, so check that the gyro reads almost nothing.
  virtual void learnAtRest(const ImuSample &sample) { static_cast<void>(sample); }

  /// Learns where the robot balances: if it stays ahead of its target, it balances further back than
  /// assumed, and the other way round.
  /// @param positionError  How far the robot is ahead of its target [m]
  virtual void learnFromPath(float positionError) { static_cast<void>(positionError); }
  /// @}

private:
  const char *name_;
  Traits traits_;
};

} // namespace balancio::estimation
