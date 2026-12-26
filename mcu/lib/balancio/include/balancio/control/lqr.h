#pragma once

#include <balancio/control/controller.h>

namespace balancio::control {

/// Duty per unit of each error. A positive gain drives forward if the robot is ahead, leans forward or is too
/// fast: that brings the wheels under the body, which then leans back.
struct LqrTuning {
  float position; ///< Per m
  float lean;     ///< Per rad
  float speed;    ///< Per m/s
  float leanRate; ///< Per rad/s
  /// The motors react about 28 ms late, so the duties on their way count too, newest first.
  float pastDuties[3];

  float heading;  ///< Per rad, against the error
  float maxTurn;  ///< Most duty that it adds to one motor and takes from the other to turn
  float friction; ///< Of the gears, as duty
};

/// Linear quadratic regulator: each command is a fixed weighted sum of the errors in position, lean, speed
/// and lean rate. Simple and fast, and in the simulator it takes stronger pushes than the MPC.
///
/// It drives both wheels alike to balance, and corrects the heading separately.
class Lqr : public Controller {
public:
  Lqr(const RobotModel &robot, const LqrTuning &tuning) : Controller("lqr"), robot_(robot), tuning_(tuning) {}

  void start() override;
  MotorCommand step(const RobotState &state, const guidance::Tracker &path, const CommandHistory &history) override;

private:
  float addFriction(float duty) const;

  const RobotModel robot_;
  const LqrTuning tuning_;
  float pastDuties_[3]{}; // Newest first, before turning and friction are added
};

} // namespace balancio::control
