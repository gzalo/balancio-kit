#pragma once

#include <Arduino.h>

#include "../pins.h"

class Led {
public:
  explicit Led(uint8_t pin) : pin_(pin) {}

  void begin() {
    pinMode(pin_, OUTPUT);
    off();
  }
  void on() { set(true); }
  void off() { set(false); }
  void set(bool lit) { digitalWrite(pin_, lit ? HIGH : LOW); }

private:
  const uint8_t pin_;
};

/// The three colors of the LED.
struct Leds {
  Led red{pins::kRed}, green{pins::kGreen}, blue{pins::kBlue};

  /// Flashes each in turn, twice, to show that they work.
  void begin() {
    for (Led *led : {&red, &green, &blue}) led->begin();
    for (int pass = 0; pass < 2; ++pass) {
      for (Led *led : {&red, &green, &blue}) {
        led->on();
        delay(70);
        led->off();
      }
    }
  }
};
