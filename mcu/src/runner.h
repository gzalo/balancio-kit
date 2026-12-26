#pragma once

#include <balancio/balancer.h>
#include <board/board.h>

/// Decides when the motors run, and what a run does.
///
/// The button:
/// - A press while running stops the motors at once.
/// - A press while stopped starts them on release.
/// - Held for a second while stopped, until the green LED lights, it starts a run of the square on release:
///   a demo without a serial cable. The next press is a normal start again.
///
/// The motors also stop if the robot falls or the IMU goes silent.
///
/// On every loop call read(), then whatever may want to stop the motors, then update().
class Runner {
public:
  /// What the robot does 8 s after it starts, if its controller follows a path.
  enum class Route { kStand, kLine, kSquare, kFigure8 };

  /// @param demo  The controller that a hold of the button starts
  Runner(Board &board, balancio::Balancer &balancer, balancio::control::Controller &demo)
      : board_(board), balancer_(balancer), demo_(demo) {}

  /// Loads the saved choice of correctBattery(). Call it after Board::begin().
  void begin();

  /// Reads the IMU, the battery and the buttons. A long press of the power button switches the board off.
  /// @param now  millis(), the same in the whole loop
  void read(uint32_t now);

  /// Starts, drives or stops the motors.
  void update(uint32_t now);

  /// Stops the motors now. Only the button starts them again.
  void disable();

  /// Whether the operator wants the motors on. They may still be off, if the PID waits for the robot to be
  /// lifted up.
  bool enabled() const { return enabled_; }

  /// Whether the robot lies on the floor.
  bool hasFallen() const { return hasSample_ && std::abs(sample_.dmpLean) > kFallenLean; }

  const balancio::estimation::ImuSample &sample() const { return sample_; } ///< The last one
  uint32_t sampleMs() const { return sampleMs_; }               ///< When it came
  bool hasNewSample() const { return hasNewSample_; }           ///< It came in this loop
  bool imuIsFresh(uint32_t now) const;                          ///< It is recent enough to balance with
  const balancio::control::MotorCommand &command() const { return command_; } ///< The last one, 0 if stopped

  /// Chooses a controller and estimator, like Balancer::use(), and prints how long a step takes.
  /// @return false, and nothing changes, if the motors are enabled or the choice isn't possible
  bool use(balancio::control::Controller &controller, balancio::estimation::Estimator &estimator);

  /// Changes the route of the next runs to the next one of the list.
  Route nextRoute();

  /// Scales the commands so that the motors act as if the battery had the voltage that the gains were tuned
  /// for. Off at first. The choice is saved on the ESP32.
  /// @return false, and nothing changes, if the motors are enabled or this board can't measure its battery
  bool correctBattery(bool on);
  bool correctsBattery() const { return correctsBattery_; }
  float volts() const { return volts_; } ///< Of the battery, over the last second. 0 if it isn't measured.

  /// Call it after something that blocked the loop: old samples and button presses don't count.
  void resynchronize();

private:
  static constexpr float kFallenLean = 0.6f; // [rad]

  void handleButton(uint32_t now);
  float batteryScale() const;
  void start(uint32_t now);
  void startRoute();
  void stop();

  Board &board_;
  balancio::Balancer &balancer_;
  balancio::control::Controller &demo_;

  balancio::estimation::ImuSample sample_{};
  bool hasNewSample_ = false, hasSample_ = false;
  uint32_t sampleMs_ = 0;

  bool measuresBattery_ = false;
  float volts_ = 0;
  bool correctsBattery_ = false;

  bool enabled_ = false; // The operator wants the motors on

  bool startOnRelease_ = false;  // The button went down while stopped
  bool heldLongEnough_ = false;  // And it has been a second
  bool chosenByHold_ = false;    // The controller and route in use were chosen by holding the button

  Route route_ = Route::kStand;
  bool routeStarted_ = false;
  uint32_t startedAt_ = 0;
  uint32_t slowestStep_ = 0; // In this run [us]
  balancio::control::MotorCommand command_{0, 0};
};
