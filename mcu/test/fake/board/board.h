#pragma once
#include <Arduino.h>
#include <array>
#include <balancio/types.h>

#include "../../../lib/board/include/board/ui/button.h"

struct Board {
  // Set by the test
  bool down = false, imuWorks = true;
  balancio::ImuSample sample{0, 0, 1, 0, 0};
  // Read by the test
  int saved = 0;

  struct {
    bool on = false;
    balancio::MotorCommand duty{0, 0};
    struct Output { int pwm; };
    void drive(const balancio::MotorCommand &d, uint32_t) { on = true, duty = d; }
    void refresh(uint32_t) {}
    void stop() { on = false; }
    Output leftOutput() const { return {0}; }
    Output rightOutput() const { return {0}; }
  } motors;
  struct FakeImu {
    const Board &board;
    bool ready() const { return true; }
    bool read(balancio::ImuSample &s) { return board.imuWorks && (s = board.sample, true); }
    struct Raw { std::array<int16_t, 3> gyro, accel; } r{};
    const Raw &raw() const { return r; }
  } imu{*this, {}};
  struct Log {
    struct Sample { int16_t gyro[2], accel[2], pwm[2]; };
    int *saved;
    void start() {}
    void markDrive() {}
    void add(const Sample &) {}
    void save(float, float) { ++*saved; }
  } runLog{&saved};
  Button button;
  struct {
    struct Led {
      bool lit = false;
      void on() { lit = true; }
      void off() { lit = false; }
    } green, blue;
  } leds;

  bool buttonDown() const { return down; }
};
