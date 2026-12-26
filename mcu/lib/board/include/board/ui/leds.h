#pragma once

#include <Arduino.h>

#include "../pins.h"

enum class Led : uint8_t { kRed = pins::kRed, kGreen = pins::kGreen, kBlue = pins::kBlue };

class Leds {
public:
  // Flashes each in turn, twice, to show that they work.
  void begin() {
    constexpr Led all[]{Led::kRed, Led::kGreen, Led::kBlue};
    for (const Led led : all) {
      pinMode(static_cast<uint8_t>(led), OUTPUT);
      set(led, false);
    }
    for (int pass = 0; pass < 2; ++pass) {
      for (const Led led : all) {
        set(led, true);
        delay(70);
        set(led, false);
      }
    }
  }

  void set(Led led, bool on) { digitalWrite(static_cast<uint8_t>(led), on ? HIGH : LOW); }
};
