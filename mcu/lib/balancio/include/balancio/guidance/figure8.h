#pragma once

#include <balancio/guidance/path.h>

namespace balancio::guidance {

/// Once round a figure 8, first the loop to the left and then the one to the right. It starts and ends in
/// the middle, where it crosses itself.
///
/// The first loop is ahead and to the left of the robot, 48 degrees from where it faces at the start, and the
/// second is opposite. The bend changes smoothly all the way. The 8 is 0.37 times as wide as it is long, and
/// its tightest radius is 0.18 times its length.
class Figure8 : public Path {
public:
  /// @param size  From the end of one loop to the end of the other. Not less than 0.4, and it uses that if it
  ///              is less [m]
  explicit Figure8(float size);

  float length() const override { return length_; }
  float curvature(float distance) const override;

private:
  float length_; // Of the path [m]
};

} // namespace balancio::guidance
