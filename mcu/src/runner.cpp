#include "runner.h"

#include <Arduino.h>
#include <algorithm>
#include <cmath>

namespace {
constexpr uint32_t kImuTimeoutMs = 100;
constexpr uint32_t kRouteAfterMs = 8000;
constexpr char kBatteryKey[] = "battery-fix";
constexpr float kTunedVolts = 7.6f; // Of the battery when the gains were tuned
constexpr float kLineLength = 1.0f, kSquareSide = 0.5f, kFigure8Size = 1.0f; // [m]

// The board and the balancing library don't know each other. Here one's reading becomes the other's sample.
balancio::estimation::ImuSample toSample(const Imu::Reading &reading) {
  balancio::estimation::ImuSample sample;
  sample.leanRate = reading.leanRate;
  sample.turnRate = reading.turnRate;
  sample.accelUp = reading.accelUp;
  sample.accelForward = reading.accelForward;
  sample.dmpLean = reading.dmpLean;
  return sample;
}
} // namespace

void Runner::begin() {
  measuresBattery_ = board_.battery.isMeasured();
  if (measuresBattery_) {
    volts_ = board_.battery.volts();
    board_.settings.load(kBatteryKey, correctsBattery_);
  }
}

void Runner::read(uint32_t now) {
  if (board_.powerButton.update(board_.powerButtonDown(), now) == Button::Event::kHeld) {
    disable(); // Also saves the run
    board_.powerOff();
  }
  Imu::Reading reading;
  hasNewSample_ = board_.imu.read(reading);
  if (hasNewSample_) {
    sample_ = toSample(reading);
    hasSample_ = true;
    sampleMs_ = now;
    if (measuresBattery_) {
      volts_ += 0.01f * (board_.battery.volts() - volts_); // Over a second: it dips when the motors pull hard
    }
  }
  handleButton(now);
  if (!imuIsFresh(now)) {
    enabled_ = false;
  }
}

bool Runner::imuIsFresh(uint32_t now) const {
  return board_.imu.ready() && hasSample_ && now - sampleMs_ <= kImuTimeoutMs;
}

float Runner::batteryScale() const {
  // Two lithium cells have 6 to 8.4 V. Anything else is a bad reading, or USB without a battery.
  return correctsBattery_ ? kTunedVolts / std::max(6.0f, std::min(volts_, 8.6f)) : 1;
}

bool Runner::correctBattery(bool on) {
  if (enabled_ || !measuresBattery_) {
    return false;
  }
  correctsBattery_ = on;
  board_.settings.save(kBatteryKey, on);
  return true;
}

void Runner::handleButton(uint32_t now) {
  switch (board_.button.update(board_.buttonDown(), now)) {
    case Button::Event::kPressed:
      startOnRelease_ = !enabled_;
      enabled_ = false;
      break;
    case Button::Event::kHeld:
      if (startOnRelease_ && balancer_.traits().followsPath) {
        heldLongEnough_ = true;
        board_.leds.green.on();
      }
      break;
    case Button::Event::kReleased:
      if (startOnRelease_) {
        if (heldLongEnough_) {
          balancer_.use(demo_);
          route_ = Route::kSquare;
        } else if (chosenByHold_) { // Back to a normal run
          balancer_.use(*balancer_.setups()[0].controller);
          route_ = Route::kStand;
        }
        chosenByHold_ = heldLongEnough_;
        enabled_ = imuIsFresh(now);
        startOnRelease_ = heldLongEnough_ = false;
        board_.leds.green.off();
      }
      break;
    case Button::Event::kNone:
      break;
  }
}

void Runner::update(uint32_t now) {
  const uint32_t began = micros();
  if (hasNewSample_) {
    balancer_.sense(sample_);
  }
  const bool upright = balancer_.isRunning() ? !balancer_.hasFallen() : balancer_.canStart();
  if (!upright && !balancer_.traits().resumesAfterFall) {
    enabled_ = false; // Stays off until the button is pressed again.
  }
  if (!enabled_ || !upright) {
    stop();
    return;
  }
  if (!hasNewSample_) {
    board_.motors.refresh(now);
    return;
  }
  if (!balancer_.isRunning()) {
    start(now);
  }
  if (!routeStarted_ && now - startedAt_ >= kRouteAfterMs) {
    startRoute();
  }
  command_ = balancer_.step();
  slowestStep_ = std::max<uint32_t>(slowestStep_, micros() - began);
  const float scale = batteryScale();
  board_.motors.drive(command_.left * scale, command_.right * scale, now);
  const auto &raw = board_.imu.raw();
  board_.runLog.add({{raw.gyro[0], raw.gyro[1]},
                     {raw.accel[1], raw.accel[2]},
                     // As if at the tuned voltage, like the models that are fitted to these runs
                     {static_cast<int16_t>(std::lround(board_.motors.leftOutput().pwm / scale)),
                      static_cast<int16_t>(std::lround(board_.motors.rightOutput().pwm / scale))}});
}

void Runner::start(uint32_t now) {
  balancer_.start();
  board_.runLog.start();
  routeStarted_ = false;
  startedAt_ = now;
  slowestStep_ = 0;
}

void Runner::startRoute() {
  routeStarted_ = true;
  if (route_ == Route::kStand || !balancer_.traits().followsPath) {
    return;
  }
  Serial.printf("DRIVE from travelled=%.3f\n", balancer_.state().travelled);
  switch (route_) {
    case Route::kStand: break;
    case Route::kLine: balancer_.path().straight(kLineLength).drive(); break;
    case Route::kSquare: balancer_.path().square(kSquareSide).drive(); break;
    case Route::kFigure8: balancer_.path().figure8(kFigure8Size).drive(); break;
  }
  board_.runLog.markDrive();
}

void Runner::stop() {
  board_.motors.stop();
  command_ = {0, 0};
  if (!balancer_.isRunning()) {
    return;
  }
  balancer_.stop();
  // Saving blocks for a second or two, which a controller that resumes by itself can't wait for.
  if (balancer_.traits().resumesAfterFall) {
    return;
  }
  const auto state = balancer_.state();
  Serial.printf("RUN %s with %s: travelled=%.3f m heading=%.1f deg slowest step=%u us\n", balancer_.controller().name(),
                balancer_.estimator().name(), state.travelled, state.heading * RAD_TO_DEG, slowestStep_);
  board_.leds.blue.on();
  board_.runLog.save(state.travelled, state.heading);
  board_.leds.blue.off();
  resynchronize();
}

void Runner::disable() {
  enabled_ = false;
  stop();
}

bool Runner::use(balancio::control::Controller &controller, balancio::estimation::Estimator &estimator) {
  if (enabled_ || !balancer_.use(controller, estimator)) {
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
  balancer_.stop();
  Serial.printf("Controller %s with %s: %u us per step, slowest %u us.\n", balancer_.controller().name(),
                balancer_.estimator().name(), total / kSteps, slowest);
  return true;
}

Runner::Route Runner::nextRoute() {
  chosenByHold_ = false;
  switch (route_) {
    case Route::kStand: route_ = Route::kLine; break;
    case Route::kLine: route_ = Route::kSquare; break;
    case Route::kSquare: route_ = Route::kFigure8; break;
    case Route::kFigure8: route_ = Route::kStand; break;
  }
  return route_;
}

void Runner::resynchronize() {
  hasSample_ = false;
  board_.button.reset(board_.buttonDown(), millis());
  startOnRelease_ = heldLongEnough_ = false;
  board_.leds.green.off();
}
