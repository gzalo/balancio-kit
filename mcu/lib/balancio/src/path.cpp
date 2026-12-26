#include <balancio/path.h>

#include <algorithm>
#include <cmath>

#include <balancio/plant.h>

namespace balancio {

Path::Preview::Preview(const Path &path)
    : speed(path.speed()), heading(path.heading()), path_(path), remaining_(path.remaining_), done_(path.done_) {}

void Path::Preview::advance() {
  const float move = Path::advance(speed, remaining_), turned = path_.turn(done_, move);
  distance += move;
  heading += turned;
  turnRate = turned / kDt;
}

void Path::start(float distanceScale) {
  *this = Path();
  scale_ = distanceScale;
}

void Path::drive(float distance) { remaining_ = distance / scale_; }

void Path::square(float side) {
  straight_ = side - 2 * kCornerRadius - kCornerRamp;
  done_ = 0;
  drive(lap());
}

void Path::update(const RobotState &state) {
  const float move = advance(speed_, remaining_);
  // Follow the path from where the robot is on it, not from where it should be: it would cut the corners
  // when it is late.
  const float off = state.heading - tangent_, along = state.speed * kDt * std::cos(off);
  tangent_ += turn(done_, along);
  aside_ = std::max(-0.5f, std::min(aside_ + state.speed * kDt * std::sin(off), 0.5f));
  ahead_ = std::max(-0.5f, std::min(ahead_ + along - move, 0.5f));
}

float Path::heading() const { return tangent_ - std::max(-0.4f, std::min(kSteer * aside_, 0.4f)) * speed_ / kSpeed; }

float Path::curvature(float distance) const {
  if (straight_ <= 0) return 0;
  const float corner = std::fmod(distance, straight_ + kCorner) - straight_;
  const float inside = std::min(corner, kCorner - corner) / kCornerRamp;
  return std::max(0.0f, std::min(inside, 1.0f)) / kCornerRadius;
}

float Path::advance(float &speed, float &remaining) {
  const float top = std::min(kSpeed, std::sqrt(2 * kAccel * std::fabs(remaining)));
  const float wanted = std::fabs(remaining) < 0.002f ? 0.0f : std::copysign(top, remaining);
  speed += std::max(-kAccel * kDt, std::min(wanted - speed, kAccel * kDt));
  const float move = speed * kDt;
  remaining = wanted == 0 && speed == 0 ? 0 : remaining - move;
  return move;
}

float Path::turn(float &done, float move) const {
  const float real = move * scale_;
  done += real;
  return curvature(done) * real;
}

} // namespace balancio
