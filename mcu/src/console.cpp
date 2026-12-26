#include "console.h"

#include <Arduino.h>
#include <cctype>

#include "motor_test.h"

void Console::help() const {
  Serial.println("With the motors disabled, send:");
  for (size_t i = 0; i < balancer_.setups().size(); ++i) {
    Serial.printf("  %u  controller %s, with estimator %s\n", static_cast<unsigned>(i + 1),
                  balancer_.setups()[i].controller->name(), balancer_.setups()[i].estimator->name());
  }
  Serial.println("  E  next estimator      G  next route        C  IMU calibration\n"
                 "  D  send stored runs    L  stream samples    B  reversal assist\n"
                 "  M  motor test          N  count turns       V  battery correction\n"
                 "  ?  this list");
}

void Console::update(uint32_t now) {
  report(now);
  const int key = Serial.read();
  if (key > 0) {
    handle(static_cast<char>(std::toupper(key)));
  }
}

void Console::report(uint32_t now) {
  if (!runner_.hasNewSample()) {
    return;
  }
  const auto left = board_.motors.leftOutput(), right = board_.motors.rightOutput();
  if (streaming_) {
    const auto &q = board_.imu.raw().quaternion;
    const auto &g = board_.imu.raw().gyro;
    const auto &a = board_.imu.raw().accel;
    Serial.printf("I,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", static_cast<unsigned long>(now), q[0], q[1], q[2], q[3],
                  g[0], g[1], g[2], left.pwm, right.pwm, a[0], a[1], a[2]);
    return;
  }
  if (now - lastReport_ < 100) {
    return;
  }
  lastReport_ = now;
  const float lean = runner_.sample().dmpLean;
  const float wanted = -(runner_.command().left + runner_.command().right) / 2 * 255;
  Serial.printf("Lean: %.4f rad (%.2f deg), target %.4f, PWM req/L/R %.0f/%d/%d, flips L/R %lu/%lu, battery %.2f V, t=%lu\n", lean,
                lean * RAD_TO_DEG, remote_.wantedLean(), wanted, left.pwm, right.pwm,
                static_cast<unsigned long>(left.reversals), static_cast<unsigned long>(right.reversals), runner_.volts(),
                static_cast<unsigned long>(now));
}

void Console::handle(char key) {
  if (key == 'L') {
    streaming_ = !streaming_;
    return;
  }
  if (key == 'G') {
    const char *name = "stand";
    switch (runner_.nextRoute()) {
      case Runner::Route::kStand: break;
      case Runner::Route::kLine: name = "drive 1 m"; break;
      case Runner::Route::kSquare: name = "drive a 0.5 m square"; break;
      case Runner::Route::kFigure8: name = "drive a 1 m figure 8"; break;
    }
    Serial.printf("After enabling: %s\n", name);
    return;
  }
  if (!std::isgraph(static_cast<unsigned char>(key))) {
    return; // Line ends
  }
  if (runner_.enabled()) {
    Serial.println("Disable the motors first.");
    return;
  }
  if (key >= '1' && key <= '9') {
    selectController(key - '1');
    return;
  }
  switch (key) {
    case 'E':
      nextEstimator();
      break;
    case 'V':
      if (runner_.correctBattery(!runner_.correctsBattery())) {
        Serial.printf("Battery %.2f V. Correction to the tuned voltage: %s.\n", runner_.volts(),
                      runner_.correctsBattery() ? "on" : "off");
      } else {
        Serial.println("This board can't measure its battery.");
      }
      break;
    case 'D':
      board_.runLog.dump();
      break;
    case 'B':
      Serial.printf("Reversal assist: +%d PWM (0 = off).\n", board_.motors.cycleReversalAssist());
      break;
    case 'C':
    case 'M':
    case 'N':
      if (!board_.imu.ready()) {
        Serial.println("Check the IMU first.");
        break;
      }
      if (key == 'C') {
        board_.calibrateImu();
      } else {
        runMotorTest(board_, key == 'N');
      }
      remote_.clearCommand();
      runner_.resynchronize();
      break;
    default:
      help();
  }
}

void Console::selectController(size_t index) {
  if (index >= balancer_.setups().size()) {
    help();
    return;
  }
  const auto &setup = balancer_.setups()[index];
  runner_.use(*setup.controller, *setup.estimator);
}

void Console::nextEstimator() {
  const auto &all = balancer_.estimators();
  size_t at = 0;
  while (all[at] != &balancer_.estimator()) ++at;
  // It ends at the one in use, if no other suits the controller.
  for (size_t i = 1; i <= all.size(); ++i) {
    if (runner_.use(balancer_.controller(), *all[(at + i) % all.size()])) return;
  }
}
