// Just enough of the ESP32 to run runner.cpp on a computer.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdlib>
constexpr double RAD_TO_DEG = 57.29577951308232;
extern uint32_t fakeMillis;
inline uint32_t millis() { return fakeMillis; }
inline uint32_t micros() { return fakeMillis * 1000; }
struct FakeSerial {
  template <typename... T> void printf(T...) {}
};
extern FakeSerial Serial;
