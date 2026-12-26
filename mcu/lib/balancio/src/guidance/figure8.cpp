#include <balancio/guidance/figure8.h>

#include <algorithm>
#include <cmath>

namespace balancio::guidance {

namespace {
constexpr float kPi = 3.14159265f;
constexpr float kMinSize = 0.4f; // [m]
// The heading swings by this to each side of its middle, as a cosine of the distance. The path only closes if
// it is a zero of the Bessel function J0, and the first one gives an 8.
constexpr float kSwing = 2.4048256f; // [rad]
// Of the 8, per length of the path. Integrated numerically.
constexpr float kSizePerLength = 0.374871f;
} // namespace

Figure8::Figure8(float size) : length_(std::max(size, kMinSize) / kSizePerLength) {}

float Figure8::curvature(float distance) const {
  const float perMeter = 2 * kPi / length_;
  return kSwing * perMeter * std::sin(perMeter * distance);
}

} // namespace balancio::guidance
