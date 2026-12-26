#pragma once

#include <balancio/types.h>

namespace balancio {

/// Knows where the robot should be, and how far off it is.
///
/// A target moves along a path: it speeds up, cruises, brakes and stops at the end. Without a path the
/// target stays put, and the robot stands on the spot.
///
/// @code
///   path.straight(1.0f).drive();
///   path.square(0.5f).drive();
/// @endcode
///
/// Distances and speeds are in the estimator's own scale, like RobotState::speed, unless they say "real".
class PathTracker {
public:
  /// Shows where the target will be, for controllers that plan ahead. Each advance() is one sample later.
  class Lookahead {
  public:
    float distance = 0; ///< Covered since now [m]
    float speed;        ///< [m/s]
    float heading;      ///< [rad]
    float turnRate = 0; ///< [rad/s]

    void advance();

  private:
    friend class PathTracker;
    explicit Lookahead(const PathTracker &path);

    const PathTracker &path_;
    float remaining_, progress_;
  };

  /// Somewhere to go. Nothing happens until drive().
  class Route {
  public:
    /// Goes there from here, instead of anywhere it was going.
    void drive();

    float length() const { return length_; } ///< [real m]

  private:
    friend class PathTracker;
    Route(PathTracker &path, float length, float sideLength) : path_(path), length_(length), sideLength_(sideLength) {}

    PathTracker &path_;
    float length_, sideLength_;
  };

  /// Forgets the path, and puts the target where the robot is.
  /// @param distanceScale  Of the estimator that gives the states
  void reset(float distanceScale);

  /// Straight on, or back if negative [real m].
  [[nodiscard]] Route straight(float distance);

  /// Once round a square to the left, with rounded corners. It ends where it started: at the beginning of a
  /// side.
  /// @param side  Width of the whole square, at least 0.38 [real m]
  [[nodiscard]] Route square(float side);

  /// Moves the target on by one sample, and compares the robot with it.
  void update(const RobotState &state);

  float positionError() const { return positionError_; } ///< How far the robot is ahead of the target [m]
  float targetSpeed() const { return targetSpeed_; }     ///< [m/s]
  /// Along the path, turned a little towards it if the robot has drifted to one side [rad].
  float targetHeading() const;
  bool isMoving() const { return remaining_ != 0; } ///< The target hasn't reached the end of the path

  /// Starts at the current target.
  Lookahead lookAhead() const { return Lookahead(*this); }

  /// How sharply the path bends to the left at this distance from its start [1/m, real m].
  float curvature(float distance) const;

private:
  static float advanceSpeedProfile(float &speed, float &remaining);
  float headingChange(float &progress, float step) const;

  static constexpr float kCruiseSpeed = 0.15f;  // [m/s]
  static constexpr float kAcceleration = 0.10f; // [m/s^2]
  // A corner bends more and more over the ramp, then keeps its radius, then straightens over another ramp.
  static constexpr float kCornerRadius = 0.15f; // [m]
  static constexpr float kCornerRamp = 0.08f;   // [m]
  static constexpr float kCornerLength = 1.5708f * kCornerRadius + kCornerRamp; // For a quarter turn [m]
  static constexpr float kSteering = 3.0f; // Turn towards the path, per distance from it [rad/m]

  float distanceScale_ = 1;
  // The target
  float remaining_ = 0;   // To the end of the path [m]
  float targetSpeed_ = 0; // [m/s]
  // The robot
  float progress_ = 0;      // Along the path [real m]
  float pathHeading_ = 0;   // Of the path where the robot is [rad]
  float positionError_ = 0; // Ahead of the target [m]
  float sidewaysError_ = 0; // To the left of the path [m]
  // The path
  float sideLength_ = 0; // Of the square, between the corners; 0 for a straight line [real m]
};

} // namespace balancio
