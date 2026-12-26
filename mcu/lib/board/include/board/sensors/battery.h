#pragma once

#include <Arduino.h>

#include "../pins.h"

class Battery {
public:
  float volts() const { return analogReadMilliVolts(pins::kBatterySense) * 133.0f / 33.0f / 1000.0f; }
};
