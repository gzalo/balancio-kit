#pragma once

#include <balancio/types.h>

namespace balancio::estimation {

/// Works out the robot's state from the IMU samples and the commands sent to the motors.
///
/// To add one: derive from this class, write update() and start() so that they fill in state_, and
/// give it to Balancer::add().
class Estimator {
public:
  /// @param name  To choose it by. It must outlive the estimator, so use a string literal.
  explicit Estimator(const char *name) : name_(name) {}
  virtual ~Estimator() = default;

  const char *name() const { return name_; }

  /// The state at the last sample.
  const RobotState &state() const { return state_; }

  /// Takes one IMU sample. Called on every sample, also with the motors off.
  /// @param history    The commands sent before this sample
  /// @param motorsOff  If the gyro reads almost nothing then, the robot is still: a chance to learn its bias
  virtual void update(const ImuSample &sample, const CommandHistory &history, bool motorsOff) = 0;

  /// Starts a run at the last sample: heading and distance count from here, and the robot is at rest.
  virtual void start() = 0;

  /// Learns where the robot balances. Called on every sample while following a path: if the robot stays
  /// ahead of its target, it balances further back than assumed, and the other way round.
  /// @param positionError  How far the robot is ahead of its target [m]
  virtual void adaptBalancePoint(float positionError) { static_cast<void>(positionError); }

  /// Whether state().speed means anything. Controllers that follow a path need it.
  virtual bool estimatesSpeed() const { return true; }

  /// Real distance per estimated distance. Multiply state().speed by it to get the real speed.
  virtual float distanceScale() const { return 1; }

protected:
  RobotState state_;

private:
  const char *name_;
};

} // namespace balancio::estimation
