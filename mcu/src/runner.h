#pragma once

#include <balancio/balancer.h>
#include <board/board.h>

// Runs the balancer on the board: when the motors start and stop, and what a run does.
//
// A press of the button stops the motors at once, or starts them on release. Held for a second, until the
// green LED lights, it starts an MPC run of the square instead, with no need for a serial cable.
class Runner {
public:
  // Done once, 8 s after starting, by controllers that follow a path.
  enum class Route { kStand, kLine, kSquare };

  Runner(Board &board, balancio::Balancer &balancer) : board_(board), balancer_(balancer) {}

  // Each loop, in this order; what may stop the motors goes in between.
  void read(uint32_t now); // IMU and button
  void update(uint32_t now);

  bool enabled() const { return enabled_; }
  void disable();
  bool imuFresh(uint32_t now) const;
  bool newSample() const { return newSample_; } // In this loop
  bool fallen() const { return hasSample_ && std::abs(sample_.dmpLean) > kFallen; }
  const balancio::ImuSample &sample() const { return sample_; }
  uint32_t sampleMs() const { return sampleMs_; }
  const balancio::WheelDuty &duty() const { return duty_; }

  // With the motors disabled. An estimator of nullptr is the controller's usual one.
  bool select(const char *controller, const char *estimator = nullptr);
  Route nextRoute();
  // After blocking the loop: the IMU's queue overflowed and the button may have moved.
  void resume();

private:
  static constexpr float kFallen = 0.6f; // [rad]

  void handleButton(uint32_t now);
  void start(uint32_t now);
  void stop();

  Board &board_;
  balancio::Balancer &balancer_;

  balancio::ImuSample sample_{};
  bool newSample_ = false, hasSample_ = false;
  uint32_t sampleMs_ = 0;

  bool enabled_ = false; // The operator wants the motors on
  bool running_ = false; // They are
  bool starting_ = false, held_ = false, chosenByHold_ = false; // Button

  Route route_ = Route::kStand;
  bool routeStarted_ = false;
  uint32_t startedAt_ = 0;
  uint32_t slowestStep_ = 0; // In this run [us]
  balancio::WheelDuty duty_{0, 0};
};
