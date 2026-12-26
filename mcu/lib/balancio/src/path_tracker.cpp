#include <balancio/path_tracker.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

namespace balancio {

namespace {
float limit(float value, float most) { return std::max(-most, std::min(value, most)); }
} // namespace

PathTracker::Lookahead::Lookahead(const PathTracker &path)
    : speed(path.targetSpeed()), heading(path.targetHeading()), path_(path), remaining_(path.remaining_),
      progress_(path.progress_) {}

void PathTracker::Lookahead::advance() {
  const float distanceStep = advanceSpeedProfile(speed, remaining_);
  const float headingStep = path_.headingChange(progress_, distanceStep);
  distance += distanceStep;
  heading += headingStep;
  turnRate = headingStep / kSamplePeriod;
}

void PathTracker::reset(float distanceScale) {
  *this = PathTracker();
  distanceScale_ = distanceScale;
}

PathTracker::Route PathTracker::straight(float distance) { return Route(*this, distance, 0); }

PathTracker::Route PathTracker::square(float side) {
  const float sideLength = side - 2 * kCornerRadius - kCornerRamp;
  return Route(*this, 4 * (sideLength + kCornerLength), sideLength);
}

void PathTracker::Route::drive() {
  path_.sideLength_ = sideLength_;
  path_.progress_ = 0;
  path_.remaining_ = length_ / path_.distanceScale_;
}

void PathTracker::update(const RobotState &state) {
  constexpr float kMaxError = 0.5f; // [m]
  const float targetStep = advanceSpeedProfile(targetSpeed_, remaining_);

  // The path bends where the robot is on it, not where the target is: a late robot would cut the corners.
  const float headingOffset = state.heading - pathHeading_;
  const float step = state.speed * kSamplePeriod * std::cos(headingOffset);
  const float sidewaysStep = state.speed * kSamplePeriod * std::sin(headingOffset);
  pathHeading_ += headingChange(progress_, step);
  sidewaysError_ = limit(sidewaysError_ + sidewaysStep, kMaxError);
  positionError_ = limit(positionError_ + step - targetStep, kMaxError);
}

float PathTracker::targetHeading() const {
  constexpr float kMaxCorrection = 0.4f; // [rad]
  // In proportion to the speed: a standing robot can't get back to the path by turning.
  return pathHeading_ - limit(kSteering * sidewaysError_, kMaxCorrection) * targetSpeed_ / kCruiseSpeed;
}

float PathTracker::curvature(float distance) const {
  if (sideLength_ <= 0) return 0;
  const float intoCorner = std::fmod(distance, sideLength_ + kCornerLength) - sideLength_; // Negative on a side
  const float fromEnds = std::min(intoCorner, kCornerLength - intoCorner);
  return std::max(0.0f, std::min(fromEnds / kCornerRamp, 1.0f)) / kCornerRadius;
}

// Moves the speed on by one sample: up to the cruise speed, then down in time to stop at the end.
// Returns the distance covered.
float PathTracker::advanceSpeedProfile(float &speed, float &remaining) {
  constexpr float kArrived = 0.002f; // [m]
  const float canStopFrom = std::sqrt(2 * kAcceleration * std::fabs(remaining));
  const float wanted =
      std::fabs(remaining) < kArrived ? 0.0f : std::copysign(std::min(kCruiseSpeed, canStopFrom), remaining);
  speed += limit(wanted - speed, kAcceleration * kSamplePeriod);
  const float step = speed * kSamplePeriod;
  remaining = wanted == 0 && speed == 0 ? 0 : remaining - step;
  return step;
}

// How much the path turns over the next step. Moves the progress on by it.
float PathTracker::headingChange(float &progress, float step) const {
  const float realStep = step * distanceScale_;
  progress += realStep;
  return curvature(progress) * realStep;
}

} // namespace balancio
