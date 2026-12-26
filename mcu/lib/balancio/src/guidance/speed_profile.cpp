#include <balancio/guidance/speed_profile.h>

#include <algorithm>
#include <cmath>

#include <balancio/robot_model.h>

namespace balancio::guidance {

float SpeedProfile::advance() {
  constexpr float kArrived = 0.002f; // [m]
  constexpr float kMaxChange = kAcceleration * kSamplePeriod;
  const float canStopFrom = std::sqrt(2 * kAcceleration * std::fabs(remaining_));
  const float wanted =
      std::fabs(remaining_) < kArrived ? 0.0f : std::copysign(std::min(kCruiseSpeed, canStopFrom), remaining_);
  speed_ += std::max(-kMaxChange, std::min(wanted - speed_, kMaxChange));
  const float step = speed_ * kSamplePeriod;
  remaining_ = wanted == 0 && speed_ == 0 ? 0 : remaining_ - step;
  return step;
}

} // namespace balancio::guidance
