#pragma once

namespace balancio::guidance {

/// How fast to go: it speeds up, cruises, and brakes in time to stop at the end.
class SpeedProfile {
public:
  static constexpr float kCruiseSpeed = 0.15f;  ///< [m/s]
  static constexpr float kAcceleration = 0.10f; ///< Also of the braking [m/s^2]

  /// Goes this far from here, backward if negative. It keeps its speed if it is moving [m].
  void start(float distance) { remaining_ = distance; }

  /// Moves on by one sample.
  /// @return the distance covered in it [m]
  float advance();

  float speed() const { return speed_; }            ///< [m/s]
  bool isMoving() const { return remaining_ != 0; } ///< It hasn't reached the end

private:
  float remaining_ = 0; // [m]
  float speed_ = 0;     // [m/s]
};

} // namespace balancio::guidance
