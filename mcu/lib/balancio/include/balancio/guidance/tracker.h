#pragma once

#include <balancio/guidance/figure8.h>
#include <balancio/guidance/line.h>
#include <balancio/guidance/path.h>
#include <balancio/guidance/speed_profile.h>
#include <balancio/guidance/square.h>
#include <balancio/robot_state.h>

#include <memory>
#include <utility>

namespace balancio::guidance {

/// Knows where the robot should be, and how far off it is.
///
/// A target moves along a Path with a SpeedProfile. Without a path the target stays put, and the robot stands
/// on the spot.
///
/// @code
///   tracker.straight(1.0f).drive();
///   tracker.square(0.5f).drive();
///   tracker.figure8(1.0f).drive();
///   tracker.follow(MyPath()).drive();
/// @endcode
///
/// The paths are in real meters. Everything else here is in the estimator's own scale, like
/// RobotState::speed.
class Tracker {
public:
  /// Somewhere to go. Nothing happens until drive().
  class Route {
  public:
    /// Goes there from here, instead of anywhere it was going.
    void drive();

    float length() const { return path_->length(); } ///< [real m]

  private:
    friend class Tracker;
    Route(Tracker &tracker, std::shared_ptr<const Path> path) : tracker_(tracker), path_(std::move(path)) {}

    Tracker &tracker_;
    std::shared_ptr<const Path> path_;
  };

  /// Shows where the target will be, for controllers that plan ahead. Each advance() is one sample later.
  class Lookahead {
  public:
    float distance = 0; ///< Covered since now [m]
    float speed;        ///< [m/s]
    float heading;      ///< [rad]
    float turnRate = 0; ///< [rad/s]

    void advance();

  private:
    friend class Tracker;
    explicit Lookahead(const Tracker &tracker);

    const Tracker &tracker_;
    SpeedProfile profile_;
    float progress_;
  };

  /// @name Where to go
  /// @{

  /// Along any path. It keeps a copy, so the path doesn't have to outlive the call.
  template <typename PathType> [[nodiscard]] Route follow(PathType path) {
    return Route(*this, std::make_shared<const PathType>(std::move(path)));
  }
  /// The same, without a copy, for a path chosen while the program runs.
  [[nodiscard]] Route follow(std::shared_ptr<const Path> path) { return Route(*this, std::move(path)); }

  [[nodiscard]] Route straight(float distance) { return follow(Line(distance)); } ///< See Line [real m]
  [[nodiscard]] Route square(float width) { return follow(Square(width)); }       ///< See Square [real m]
  [[nodiscard]] Route figure8(float size) { return follow(Figure8(size)); }      ///< See Figure8 [real m]

  bool isMoving() const { return profile_.isMoving(); } ///< The target hasn't reached the end of the path
  /// @}

  /// @name For the balancer
  /// @{

  /// Forgets the path, and puts the target where the robot is.
  /// @param distanceScale  Of the estimator that gives the states
  void reset(float distanceScale);

  /// Moves the target on by one sample, and compares the robot with it.
  void update(const RobotState &state);
  /// @}

  /// @name For the controllers
  /// @{

  float positionError() const { return positionError_; }   ///< How far the robot is ahead of the target [m]
  float targetSpeed() const { return profile_.speed(); }   ///< [m/s]
  /// Along the path, turned a little towards it if the robot has drifted to one side [rad].
  float targetHeading() const;
  Lookahead lookAhead() const { return Lookahead(*this); } ///< Starts at the current target
  /// @}

private:
  float headingChange(float &progress, float step) const;

  float distanceScale_ = 1;
  std::shared_ptr<const Path> path_; // None: stand
  SpeedProfile profile_;             // Of the target
  // The robot
  float progress_ = 0;      // Along the path [real m]
  float pathHeading_ = 0;   // Of the path where the robot is [rad]
  float positionError_ = 0; // Ahead of the target [m]
  float sidewaysError_ = 0; // To the left of the path [m]
};

} // namespace balancio::guidance
