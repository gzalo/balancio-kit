#pragma once

#include <balancio/guidance/path.h>

namespace balancio::guidance {

/// Once round a square to the left, with rounded corners. It ends where it started: at the beginning of a
/// side.
class Square : public Path {
public:
  /// @param width  Of the whole square. The corners need at least 0.38, and it uses that if it is less [m]
  explicit Square(float width);

  float length() const override;
  float curvature(float distance) const override;

private:
  float sideLength_; // Of the straight part, between the corners [m]
};

} // namespace balancio::guidance
