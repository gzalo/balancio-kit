#pragma once
#include <Arduino.h>
#include <array>
#include <balancio/types.h>

#include "../../../lib/board/include/board/ui/button.h"

enum class Led { kRed, kGreen, kBlue };

struct Board {
  // Set by the test
  bool down = false, imuWorks = true;
  balancio::ImuSample sample{0, 0, 1, 0, 0};
  // Read by the test
  int saved = 0;

  struct {
    bool on = false;
    balancio::WheelDuty duty{0, 0};
    struct Output { int pwm; };
    void drive(const balancio::WheelDuty &d, uint32_t) { on = true, duty = d; }
    void refresh(uint32_t) {}
    void stop() { on = false; }
    Output leftOutput() const { return {0}; }
    Output rightOutput() const { return {0}; }
  } motors;
  struct {
    struct Raw { std::array<int16_t, 3> gyro, accel; } r{};
    const Raw &raw() const { return r; }
  } imu;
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
    bool green = false;
    void set(Led led, bool on) { if (led == Led::kGreen) green = on; }
  } leds;

  bool readImu(balancio::ImuSample &s) { return imuWorks && (s = sample, true); }
  bool imuReady() const { return true; }
  bool buttonDown() const { return down; }
};
