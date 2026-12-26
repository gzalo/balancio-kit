#pragma once

#include "types.h"

namespace balancio {

// Where the robot should be: the path as its curvature by distance, the speed along it, and how far off
// the robot is. Without drive() or square() it is a point to stand on.
class Path {
public:
  // The reference, one sample further with each advance().
  class Preview {
  public:
    float distance = 0; // From where the reference is now [m]
    float speed;        // [m/s]
    float heading;      // [rad]
    float turnRate = 0; // [rad/s]

    void advance();

  private:
    friend class Path;
    explicit Preview(const Path &path);
    const Path &path_;
    float remaining_, done_;
  };

  // Stand here. distanceScale: of the estimator.
  void start(float distanceScale);

  // Drive this far [m] from here.
  void drive(float distance);

  // Drive a square to the left with rounded corners, this wide [m], and end where it started. It starts
  // at the end of a corner.
  void square(float side);

  // Every sample of a run.
  void update(const RobotState &state);

  float ahead() const { return ahead_; } // How far the robot is ahead of the reference [m]
  float speed() const { return speed_; } // Wanted [m/s]
  // Wanted: along the path, and back to it while it drives.
  float heading() const;
  bool moving() const { return remaining_ != 0; }
  Preview preview() const { return Preview(*this); }

  float lap() const { return 4 * (straight_ + kCorner); }

  // Of the path [1/m, left positive], after this distance. It ramps up and down in the corners.
  float curvature(float distance) const;

private:
  // One sample of the speed profile: speed up and brake at kAccel, so that it stops where asked.
  static float advance(float &speed, float &remaining);

  // The change of heading of the path along that move.
  float turn(float &done, float move) const;

  static constexpr float kSpeed = 0.15f; // [m/s]
  static constexpr float kAccel = 0.10f; // [m/s^2]
  static constexpr float kCornerRadius = 0.15f, kCornerRamp = 0.08f;      // Of the curvature [m]
  static constexpr float kCorner = 1.5708f * kCornerRadius + kCornerRamp; // Length [m]
  static constexpr float kSteer = 3.0f;                                   // Towards the path [rad/m]

  float scale_ = 1;
  float remaining_ = 0, speed_ = 0;   // Of the reference
  float done_ = 0, tangent_ = 0;      // Of the path, where the robot is on it
  float ahead_ = 0, aside_ = 0;       // Of the robot, the second to the left of the path
  float straight_ = 0;                // Length of the sides between the corners [m]
};

} // namespace balancio
