#pragma once

namespace balancio::guidance {

/// The shape of a way to go, whatever the speed: how much it bends at each point.
///
/// To add one: derive from this class, and give it to Tracker::follow(). The robot starts at distance 0,
/// facing along the path.
class Path {
public:
  virtual ~Path() = default;

  /// From the start to the end. Negative if the robot drives it backward [m].
  virtual float length() const = 0;

  /// How sharply it bends to the left there: 1 / radius, or 0 where it is straight [1/m].
  ///
  /// Change it gradually, because the robot can't start to turn at once. It is also asked for a little before
  /// the start and after the end.
  /// @param distance  From the start, negative if the length is [m]
  virtual float curvature(float distance) const = 0;
};

} // namespace balancio::guidance
