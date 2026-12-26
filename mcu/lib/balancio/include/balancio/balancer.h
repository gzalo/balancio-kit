#pragma once

#include <balancio/control/controller.h>
#include <balancio/estimation/estimator.h>
#include <balancio/guidance/tracker.h>

#include <vector>

namespace balancio {

/// Balances the robot with one controller and one estimator out of those it is given. This is the library's
/// main class. It has no hardware: give it IMU samples and it returns motor commands.
///
/// @code
///   balancio::Plugins plugins;              // Every controller and estimator, from plugins.h
///   auto &balancer = plugins.balancer;
///   balancer.use(plugins.mpc);
///
///   // Every 10 ms:
///   balancer.sense(sample);
///   if (startPressed && balancer.canStart()) balancer.start();
///   if (balancer.hasFallen()) balancer.stop();
///   if (balancer.isRunning()) {
///     const balancio::control::MotorCommand command = balancer.step();
///     // Drive the motors with command.left and command.right
///   } else {
///     // Stop the motors
///   }
///
///   // At any time in a run:
///   balancer.path().straight(1.0f).drive();
/// @endcode
///
/// All the estimators run all the time. Only the chosen one feeds the controller, but the others can be
/// compared with it on the same run.
class Balancer {
public:
  /// A controller, and the estimator it works best with.
  struct Setup {
    control::Controller *controller;
    estimation::Estimator *estimator;
  };

  /// @name Adding. The library's own controllers and estimators use this too, see plugins.h.
  /// @{

  /// Makes a controller available, with the estimator it works best with. The first one added is the
  /// default, and there must be one before anything else is called. Both must outlive the balancer.
  /// @return false, and nothing changes, if another one has the same name, or if the controller follows a path
  ///         but the estimator doesn't estimate the speed
  bool add(control::Controller &controller, estimation::Estimator &estimator);

  /// Makes an estimator available that isn't the best one for any controller, to compare it or to use it with
  /// use(). It must outlive the balancer.
  /// @return false, and nothing changes, if a different one has the same name
  bool add(estimation::Estimator &estimator);
  /// @}

  /// @name Choosing. Not during a run.
  /// @{

  /// Chooses a controller, with the estimator of its setup.
  /// @return false, and nothing changes, if it isn't in a setup
  bool use(control::Controller &controller);

  /// Chooses a controller with another estimator, one of estimators().
  /// @return false, and nothing changes, if the controller follows a path but the estimator doesn't estimate
  ///         the speed
  bool use(control::Controller &controller, estimation::Estimator &estimator);

  /// The same by name, for names that a user types. In code, prefer use(): it can't be misspelled.
  /// @return false, and nothing changes, also if a name is unknown
  bool select(const char *controller, const char *estimator = nullptr);

  const std::vector<Setup> &setups() const { return setups_; }
  const std::vector<estimation::Estimator *> &estimators() const { return estimators_; }
  control::Controller &controller() const { return *active_.controller; } ///< The chosen one
  estimation::Estimator &estimator() const { return *active_.estimator; }      ///< The chosen one
  const control::Traits &traits() const { return active_.controller->traits(); }
  /// @}

  /// @name Running
  /// @{

  /// Takes an IMU sample. Call it on every one, also between runs, before anything else. Between runs the
  /// motors must be off: that is when the estimators learn the bias of the gyro.
  void sense(const estimation::ImuSample &sample);

  /// Whether the robot is upright enough to start.
  bool canStart() const;

  /// Whether it leans too far to recover. The balancer doesn't stop by itself: call stop(), and stop the
  /// motors.
  bool hasFallen() const;

  /// Starts a run at the last sample.
  void start();

  /// Ends the run. The motors must stop too.
  void stop() { running_ = false; }

  bool isRunning() const { return running_; }

  /// Call it once on every sample of a run, including the first, and send the result to the motors.
  control::MotorCommand step();

  RobotState state() const { return active_.estimator->state(); } ///< From the chosen estimator
  guidance::Tracker &path() { return path_; }                                  ///< To tell the robot where to go
  /// @}

private:
  std::vector<Setup> setups_;
  std::vector<estimation::Estimator *> estimators_;
  Setup active_{nullptr, nullptr};
  guidance::Tracker path_;
  control::CommandHistory history_{};
  bool running_ = false;
};

} // namespace balancio
