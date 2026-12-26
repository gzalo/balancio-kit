#include <board/board.h>

#include <Arduino.h>

#include "timer.h"

namespace {
constexpr char kOffsetsKey[] = "imu-offsets";
}

void Board::begin() {
  pinMode(pins::kButton, INPUT_PULLUP);
  motors.begin();
  leds.begin();
  button.reset(buttonDown(), millis());
  settings.begin();
  settings.load(kOffsetsKey, offsets_);
  imu.begin(offsets_);
  runLog.begin();
  startControlTimer();
}

bool Board::tick() { return takeControlTick(); }

void Board::calibrateImu() {
  ImuOffsets candidate;
  if (imu.calibrate(candidate) && imu.startDmp(candidate)) {
    offsets_ = candidate;
    Serial.println(settings.save(kOffsetsKey, offsets_)
                       ? "IMU offsets saved on the ESP32."
                       : "IMU offsets are active until reset. Flash storage write failed.");
  } else {
    restartImu();
    if (imu.ready()) {
      Serial.println("Previous IMU offsets restored.");
    }
  }
}
