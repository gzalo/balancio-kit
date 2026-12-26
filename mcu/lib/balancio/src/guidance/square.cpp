#include <balancio/guidance/square.h>

#include <algorithm>
#include <cmath>

namespace balancio::guidance {

namespace {
// A corner bends more and more over the ramp, then keeps its radius, then straightens over another ramp.
constexpr float kCornerRadius = 0.15f; // [m]
constexpr float kCornerRamp = 0.08f;   // [m]
constexpr float kCornerLength = 1.5708f * kCornerRadius + kCornerRamp; // For a quarter turn [m]
} // namespace

Square::Square(float width) : sideLength_(std::max(width - 2 * kCornerRadius - kCornerRamp, 0.0f)) {}

float Square::length() const { return 4 * (sideLength_ + kCornerLength); }

float Square::curvature(float distance) const {
  const float intoCorner = std::fmod(distance, sideLength_ + kCornerLength) - sideLength_; // Negative on a side
  const float fromEnds = std::min(intoCorner, kCornerLength - intoCorner);
  return std::max(0.0f, std::min(fromEnds / kCornerRamp, 1.0f)) / kCornerRadius;
}

} // namespace balancio::guidance
