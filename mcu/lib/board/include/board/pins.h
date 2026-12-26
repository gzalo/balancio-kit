#pragma once

#include <cstdint>

/// Which ESP32 pin goes where.
namespace pins {
constexpr uint8_t kMotorEnable = 23; // DRV8833 nSLEEP, shared by both motors
constexpr uint8_t kIn1 = 22, kIn2 = 21, kIn3 = 19, kIn4 = 18;
constexpr uint8_t kBatterySense = 36; // VIN through 100k/33k, from board rev 1.1 on
constexpr uint8_t kPowerHold = 25;   // From rev 1.1 on: high keeps the board on
constexpr uint8_t kPowerButton = 39; // From rev 1.1 on: low when pressed
constexpr uint8_t kSda = 26, kScl = 27;
constexpr uint8_t kButton = 0; // BOOT, low when pressed
constexpr uint8_t kRed = 13, kGreen = 14, kBlue = 12;
} // namespace pins
