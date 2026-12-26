#pragma once

#include "actuators/motors.h"
#include "pins.h"
#include "sensors/battery.h"
#include "sensors/imu.h"
#include "storage/run_log.h"
#include "storage/settings.h"
#include "timer.h"
#include "ui/button.h"
#include "ui/leds.h"

// The Balancio board: what is soldered to it, in the robot's frame. It knows nothing of balancing.
class Board {
public:
  Imu imu;
  Battery battery;
  Motors motors;
  Button button;
  Leds leds;
  Settings settings;
  RunLog runLog;

  // Motors off. Flashes the LEDs, and starts the IMU with the offsets saved on this board.
  void begin();

  // The newest IMU sample; false if there is none since the last call.
  bool readImu(balancio::ImuSample &sample) { return imuReady_ && imu.read(sample); }
  bool imuReady() const { return imuReady_; }
  // Blocks, with the operator at the serial port. The motors must be off.
  void calibrateImu();
  // After Imu::startRaw().
  void restartImu() { imuReady_ = imu.startDmp(offsets_); }

  bool buttonDown() const { return digitalRead(pins::kButton) == LOW; }

private:
  ImuOffsets offsets_ = kDefaultImuOffsets;
  bool imuReady_ = false;
};
