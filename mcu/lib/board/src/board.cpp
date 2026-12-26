#include <board/board.h>

#include <Arduino.h>

#include "timer.h"

namespace {
constexpr char kOffsetsKey[] = "imu-offsets";
}

void Board::begin() {
  // The power button came with the battery sensor. An older board leaves these pins unconnected.
  hasPowerButton_ = battery.isMeasured();
  if (hasPowerButton_) {
    pinMode(pins::kPowerHold, OUTPUT);
    digitalWrite(pins::kPowerHold, HIGH);
    pinMode(pins::kPowerButton, INPUT);
  }
  pinMode(pins::kButton, INPUT_PULLUP);
  motors.begin();
  leds.begin();
  button.reset(buttonDown(), millis());
  powerButton.reset(powerButtonDown(), millis()); // Still down from switching on
  settings.begin();
  settings.load(kOffsetsKey, offsets_);
  imu.begin(offsets_);
  runLog.begin();
  startControlTimer();
}

bool Board::tick() { return takeControlTick(); }

void Board::powerOff() {
  motors.stop();
  for (Led *led : {&leds.red, &leds.green, &leds.blue}) led->on(); // Off when it is time to let go
  digitalWrite(pins::kPowerHold, LOW);
  delay(500);
  for (Led *led : {&leds.red, &leds.green, &leds.blue}) led->off();
  while (powerButtonDown()) delay(10); // Until then the button itself keeps the power on
  delay(200);
  while (!powerButtonDown()) delay(10);
  ESP.restart();
  while (true) {}
}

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
