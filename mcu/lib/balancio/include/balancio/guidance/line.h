#pragma once

#include <balancio/guidance/path.h>

namespace balancio::guidance {

/// Straight on, or back if the length is negative.
class Line : public Path {
public:
  /// @param length  [m]
  explicit Line(float length) : length_(length) {}

  float length() const override { return length_; }
  float curvature(float) const override { return 0; }

private:
  float length_;
};

} // namespace balancio::guidance
