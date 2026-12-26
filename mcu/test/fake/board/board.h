#pragma once
#include <Arduino.h>
#include <array>

#include "../../../lib/board/include/board/ui/button.h"

struct Imu {
  struct Reading { float leanRate, turnRate, accelUp, accelForward, dmpLean; };
  struct Raw { std::array<int16_t, 3> gyro, accel; };
  // Set by the test
  bool works = true;
  Reading reading{0, 0, 1, 0, 0};

  bool ready() const { return true; }
  bool read(Reading &out) { return works && (out = reading, true); }
  Raw raw() const { return {}; }
};

struct Board {
  // Set by the test
  bool down = false;
  // Read by the test
  int saved = 0;

  struct {
    bool on = false;
    float left = 0, right = 0;
    struct Output { int pwm; };
    void drive(float l, float r, uint32_t) { on = true, left = l, right = r; }
    void refresh(uint32_t) {}
    void stop() { on = false; }
    Output leftOutput() const { return {0}; }
    Output rightOutput() const { return {0}; }
  } motors;
  Imu imu;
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
