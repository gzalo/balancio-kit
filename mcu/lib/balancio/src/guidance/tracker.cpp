#include <balancio/guidance/tracker.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

namespace balancio::guidance {

namespace {
float limit(float value, float most) { return std::max(-most, std::min(value, most)); }
} // namespace

void Tracker::Route::drive() {
  tracker_.path_ = path_;
  tracker_.progress_ = 0;
  tracker_.profile_.start(path_->length() / tracker_.distanceScale_);
}

Tracker::Lookahead::Lookahead(const Tracker &tracker)
    : speed(tracker.targetSpeed()), heading(tracker.targetHeading()), tracker_(tracker), profile_(tracker.profile_),
      progress_(tracker.progress_) {}

void Tracker::Lookahead::advance() {
  const float distanceStep = profile_.advance();
  const float headingStep = tracker_.headingChange(progress_, distanceStep);
  distance += distanceStep;
  speed = profile_.speed();
  heading += headingStep;
  turnRate = headingStep / kSamplePeriod;
}

void Tracker::reset(float distanceScale) {
  *this = Tracker();
  distanceScale_ = distanceScale;
}

void Tracker::update(const RobotState &state) {
  constexpr float kMaxError = 0.5f; // [m]
  const float targetStep = profile_.advance();

  // The path bends where the robot is on it, not where the target is: a late robot would cut the corners.
  const float headingOffset = state.heading - pathHeading_;
  const float step = state.speed * kSamplePeriod * std::cos(headingOffset);
  const float sidewaysStep = state.speed * kSamplePeriod * std::sin(headingOffset);
  pathHeading_ += headingChange(progress_, step);
  sidewaysError_ = limit(sidewaysError_ + sidewaysStep, kMaxError);
  positionError_ = limit(positionError_ + step - targetStep, kMaxError);
}

float Tracker::targetHeading() const {
  constexpr float kSteering = 3.0f;      // Turn towards the path, per distance from it [rad/m]
  constexpr float kMaxCorrection = 0.4f; // [rad]
  // In proportion to the speed: a standing robot can't get back to the path by turning.
  return pathHeading_ -
         limit(kSteering * sidewaysError_, kMaxCorrection) * targetSpeed() / SpeedProfile::kCruiseSpeed;
}

// How much the path turns over the next step. Moves the progress on by it.
float Tracker::headingChange(float &progress, float step) const {
  const float realStep = step * distanceScale_;
  progress += realStep;
  return path_ ? path_->curvature(progress) * realStep : 0;
}

} // namespace balancio::guidance
