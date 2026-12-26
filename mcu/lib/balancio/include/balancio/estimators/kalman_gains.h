#pragma once

namespace balancio {

// Lean, speed and lean rate after 10 ms, from those before and the duty; gains on lean and lean rate errors.
struct KalmanGains {
  float a[3][3], b[3], l[3][2];
};

} // namespace balancio
