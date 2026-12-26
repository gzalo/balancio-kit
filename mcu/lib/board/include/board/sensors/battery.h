#pragma once

#include <Arduino.h>

#include "../pins.h"

class Battery {
public:
  /// Of both cells together, before the regulator.
  float volts() const { return analogReadMilliVolts(pins::kBatterySense) * 133.0f / 33.0f / 1000.0f; }
};
