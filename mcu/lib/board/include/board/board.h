#pragma once

#include <board/actuators/motors.h>
#include <board/pins.h>
#include <board/sensors/battery.h>
#include <board/sensors/imu.h>
#include <board/storage/run_log.h>
#include <board/storage/settings.h>
#include <board/ui/button.h>
#include <board/ui/leds.h>

/// The Balancio board: an ESP32 with an MPU6050, two motors, a button and three LEDs.
///
/// It knows nothing about balancing. Create one, as a global, and call begin() in setup():
///
/// @code
///   Board board;
///   void setup() { board.begin(); }
///   void loop() {
///     if (!board.tick()) return;
///     Imu::Reading reading;
///     if (board.imu.read(reading)) board.motors.drive(0.1f, 0.1f, millis());
///   }
/// @endcode
class Board {
public:
  Imu imu;
  Battery battery;
  Motors motors;
  Button button, powerButton;
  Leds leds;
  Settings settings;
  RunLog runLog;

  /// Starts everything, with the motors off, and flashes the LEDs. Uses the IMU offsets saved on this board
  /// if there are any. Call it at the start of setup(): from rev 1.1 on, the board goes off again if
  /// the power button is released before this.
  void begin();

  /// True once every 10 ms, the period of the control loop. Do nothing in loop() until then.
  bool tick();

  /// Measures the IMU offsets with the operator's help over serial, and saves them. Takes minutes, and
  /// nothing else runs meanwhile: the motors must be off.
  void calibrateImu();

  /// Makes imu.read() work again after Imu::startRaw().
  void restartImu() { imu.startDmp(offsets_); }

  /// The button right now, without debouncing.
  bool buttonDown() const { return digitalRead(pins::kButton) == LOW; }

  /// The power button right now, without debouncing. Always false before board rev 1.1, which has none.
  bool powerButtonDown() const { return hasPowerButton_ && digitalRead(pins::kPowerButton) == LOW; }

  /// Stops the motors and switches the board off, once the power button is released. Doesn't return. With USB
  /// connected the ESP32 stays on: it waits for the next press, and restarts.
  [[noreturn]] void powerOff();

private:
  bool hasPowerButton_ = false;
  ImuOffsets offsets_ = kDefaultImuOffsets;
};
