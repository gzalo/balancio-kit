#include "runner.h"

#include <Arduino.h>
#include <algorithm>

namespace {
constexpr uint32_t kImuTimeoutMs = 100;
constexpr uint32_t kRouteAfterMs = 8000;
constexpr float kLineLength = 1.0f, kSquareSide = 0.5f; // [m]
} // namespace

void Runner::read(uint32_t now) {
  newSample_ = board_.readImu(sample_);
  if (newSample_) {
    hasSample_ = true;
    sampleMs_ = now;
  }
  handleButton(now);
  if (!imuFresh(now)) {
    enabled_ = false;
  }
}

bool Runner::imuFresh(uint32_t now) const {
  return board_.imuReady() && hasSample_ && now - sampleMs_ <= kImuTimeoutMs;
}

void Runner::handleButton(uint32_t now) {
  switch (board_.button.update(board_.buttonDown(), now)) {
    case Button::Event::kPressed:
      starting_ = !enabled_;
      enabled_ = false;
      break;
    case Button::Event::kHeld:
      if (starting_ && balancer_.rules().followsPath) {
        held_ = true;
        board_.leds.set(Led::kGreen, true);
      }
      break;
    case Button::Event::kReleased:
      if (starting_) {
        if (held_ || chosenByHold_) { // The run after one chosen by a hold is a normal one again.
          balancer_.select(held_ ? "mpc" : balancer_.setups()[0].controller->name());
          route_ = held_ ? Route::kSquare : Route::kStand;
        }
        chosenByHold_ = held_;
        enabled_ = imuFresh(now);
        starting_ = held_ = false;
        board_.leds.set(Led::kGreen, false);
      }
      break;
    case Button::Event::kNone:
      break;
  }
}

void Runner::update(uint32_t now) {
  const uint32_t began = micros();
  if (newSample_) {
    balancer_.sense(sample_, !enabled_);
  }
  const bool upright = balancer_.upright(running_);
  if (!upright && !balancer_.rules().resumesAfterFall) {
    enabled_ = false; // Stays off until the button is pressed again.
  }
  if (!enabled_ || !upright) {
    stop();
    return;
  }
  if (!newSample_) {
    board_.motors.refresh(now);
    return;
  }
  if (!running_) {
    start(now);
  }
  if (balancer_.rules().followsPath && route_ != Route::kStand && !routeStarted_ && now - startedAt_ >= kRouteAfterMs) {
    routeStarted_ = true;
    Serial.printf("DRIVE from travelled=%.3f\n", balancer_.state().travelled);
    if (route_ == Route::kSquare) {
      balancer_.path().square(kSquareSide);
    } else {
      balancer_.path().drive(kLineLength);
    }
    board_.runLog.markDrive();
  }
  duty_ = balancer_.step();
  slowestStep_ = std::max<uint32_t>(slowestStep_, micros() - began);
  board_.motors.drive(duty_, now);
  const auto &raw = board_.imu.raw();
  board_.runLog.add({{raw.gyro[0], raw.gyro[1]},
                     {raw.accel[1], raw.accel[2]},
                     {static_cast<int16_t>(board_.motors.leftOutput().pwm),
                      static_cast<int16_t>(board_.motors.rightOutput().pwm)}});
}

void Runner::start(uint32_t now) {
  balancer_.start();
  board_.runLog.start();
  running_ = true;
  routeStarted_ = false;
  startedAt_ = now;
  slowestStep_ = 0;
}

void Runner::stop() {
  board_.motors.stop();
  duty_ = {0, 0};
  if (!running_) {
    return;
  }
  running_ = false;
  // Saving blocks for a second or two, which a controller that resumes by itself can't wait for.
  if (balancer_.rules().resumesAfterFall) {
    return;
  }
  const auto &state = balancer_.state();
  Serial.printf("RUN %s with %s: travelled=%.3f m heading=%.1f deg slowest step=%u us\n", balancer_.controller().name(),
                balancer_.estimator().name(), state.travelled, state.heading * RAD_TO_DEG, slowestStep_);
  board_.leds.set(Led::kBlue, true);
  board_.runLog.save(state.travelled, state.heading);
  board_.leds.set(Led::kBlue, false);
  resume();
}

void Runner::disable() {
  enabled_ = false;
  stop();
}

bool Runner::select(const char *controller, const char *estimator) {
  if (enabled_ || !balancer_.select(controller, estimator)) {
    return false;
  }
  chosenByHold_ = false;
  // The motors are off: this only times the controller, and the next run starts it again.
  constexpr int kSteps = 20;
  balancer_.start();
  uint32_t total = 0, slowest = 0;
  for (int i = 0; i < kSteps; ++i) {
    const uint32_t start = micros();
    balancer_.step();
    const uint32_t took = micros() - start;
    total += took;
    slowest = std::max(slowest, took);
  }
  Serial.printf("Controller %s with %s: %u us per step, slowest %u us.\n", balancer_.controller().name(),
                balancer_.estimator().name(), total / kSteps, slowest);
  return true;
}

Runner::Route Runner::nextRoute() {
  chosenByHold_ = false;
  route_ = route_ == Route::kStand ? Route::kLine : route_ == Route::kLine ? Route::kSquare : Route::kStand;
  return route_;
}

void Runner::resume() {
  hasSample_ = false;
  board_.button.reset(board_.buttonDown(), millis());
  starting_ = held_ = false;
  board_.leds.set(Led::kGreen, false);
}
