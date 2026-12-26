#include "motor_test.h"

#include <Arduino.h>

void runMotorTest(Board &board, bool countTurns) {
  constexpr int duties[] = {0, 15, 25, 35, 45, 60, 80, 100, 130, 170, 210, 255};
  constexpr int kSamples = 1000;
  static int16_t samples[kSamples][3];
  while (Serial.available()) Serial.read();
  Serial.println("Motor test: starts in 3 s. Any key or the enable button stops it.");
  board.imu.startRaw();
  bool aborted = false;
  const auto stopRequested = [&] {
    aborted = aborted || Serial.available() || board.buttonDown();
    return aborted;
  };
  const auto hold = [&](uint32_t duration) {
    const uint32_t start = millis();
    while (!stopRequested() && millis() - start < duration) delay(2);
  };
  hold(3000);
  for (int run = 0; run < (countTurns ? 1 : 4) && !aborted; ++run) {
    const bool leftWheel = run < 2;
    const int sign = run % 2 ? -1 : 1;
    for (const int duty : duties) {
      if (countTurns && duty != 60) continue;
      const int pwm = sign * duty;
      board.motors.drivePwm(leftWheel ? pwm : 0, leftWheel ? 0 : pwm, millis());
      hold(countTurns ? 9000 : 500);
      float volts = 0;
      const uint32_t start = micros();
      for (int i = 0; i < kSamples && !stopRequested(); ++i) {
        while (micros() - start < i * 1000u) {}
        board.imu.readRawAccel(samples[i]);
        if (i % 50 == 0) volts += board.battery.volts() / 20;
      }
      const uint32_t elapsed = micros() - start;
      if (aborted) break;
      Serial.printf("CAP wheel=%c pwm=%d battery=%.3f us=%lu bytes=%u\n", leftWheel ? 'L' : 'R', pwm,
                    volts, static_cast<unsigned long>(elapsed),
                    static_cast<unsigned>(sizeof(samples)));
      Serial.write(reinterpret_cast<const uint8_t *>(samples), sizeof(samples));
      Serial.println();
      if (countTurns) {
        Serial.flush();
        while (!stopRequested() && micros() - start < 11000000u) delay(1);
      }
    }
    board.motors.stop();
    hold(1000);
  }
  board.motors.stop();
  Serial.println(aborted ? "Motor test stopped." : "Motor test done.");
  while (Serial.available()) Serial.read();
  board.restartImu();
}
