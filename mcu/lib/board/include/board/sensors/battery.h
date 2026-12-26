#pragma once

#include <Arduino.h>

#include "../pins.h"

/// The battery voltage. Only from board rev 1.1 on: on rev 1.0 nothing is connected to the pin, and it reads
/// about 0.6 V whatever the battery has.
class Battery {
public:
  /// Of both cells together, before the regulator.
  float volts() const { return analogReadMilliVolts(pins::kBatterySense) * 133.0f / 33.0f / 1000.0f; }
};
