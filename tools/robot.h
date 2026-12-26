// A simulated Balancio: two wheels driven through gears with play and friction, late motors, a noisy IMU.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// Fitted by fit_robot.cpp, in this order. Duty is -1 to 1.
struct RobotParams {
  double stall;         // Motor torque at full duty, at the wheel [N m]
  double motorInertia;  // [kg m^2]
  double bodyInertia;   // [kg m^2]
  double delay;         // [s]
  double friction;      // Of moving gears, as duty
  double play;          // Of the gears, each way [rad]
  double balanceLean;   // [rad]
  double stick;         // Extra friction at rest, as duty
  double stickSpeed;    // Speed at which it fades [rad/s]
  double noLoadSpeed;   // [rad/s]
  double deadDuty;      // Duty below which the motor gives no torque
  double sensorHeight;  // Of the accelerometer, above the axle [m]
};
constexpr int kParams = sizeof(RobotParams) / sizeof(double);

// The CAD estimates that the runs can't tell apart from the fitted values.
constexpr double kRadius = 0.033, kWheelMass = 0.033, kWheelInertia = 2.384e-5, kBodyMass = 0.24;
constexpr double kBodyHeight = 0.0292, kTrack = 0.1045, kGravity = 9.81;

inline double motorTorque(const RobotParams &p, double duty, double speed) {
  duty = duty > 0 ? std::max(duty - p.deadDuty, 0.0) : std::min(duty + p.deadDuty, 0.0);
  return p.stall * (duty - speed / p.noLoadSpeed);
}

// One motor and its gears. Returns the torque on the wheel, which turns at `wheel` relative to the body.
struct Gear {
  double speed = 0, gap = 0;
  double step(const RobotParams &p, double duty, double wheel, double h) {
    const double pressed = gap > p.play ? gap - p.play : gap < -p.play ? gap + p.play : 0;
    double torque = pressed != 0 ? 10 * pressed + 0.01 * (speed - wheel) : 0;
    torque = pressed > 0 ? std::max(torque, 0.0) : std::min(torque, 0.0);
    const double next = speed + h * (motorTorque(p, duty, speed) - torque) / p.motorInertia;
    const double rest = std::exp(-speed * speed / p.stickSpeed / p.stickSpeed);
    const double lost = h * p.stall * (p.friction + p.stick * rest) / p.motorInertia;
    speed = std::fabs(next) <= lost ? 0 : next - std::copysign(lost, next);
    gap += h * (speed - wheel);
    return torque;
  }
};

struct Body {
  double lean = 0, speed = 0, rate = 0;
  // torque: of both wheels. push: disturbance about the axle.
  void step(const RobotParams &p, double torque, double push, double h) {
    const double a11 = kBodyMass + 2 * kWheelMass + 2 * kWheelInertia / kRadius / kRadius;
    const double a12 = kBodyMass * kBodyHeight, a22 = p.bodyInertia + a12 * kBodyHeight;
    const double det = a11 * a22 - a12 * a12;
    const double f1 = torque / kRadius + a12 * std::sin(lean) * rate * rate;
    const double f2 = -torque + a12 * kGravity * std::sin(lean - p.balanceLean) + push;
    speed += h * (a22 * f1 - a12 * f2) / det;
    rate += h * (-a12 * f1 + a11 * f2) / det;
    lean += h * rate;
  }
};

inline std::vector<RobotParams> loadRobots(const std::string &path) {
  std::vector<RobotParams> robots;
  std::ifstream file(path);
  for (std::string line; std::getline(file, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream in(line);
    RobotParams p;
    double *value = &p.stall;
    for (int i = 0; i < kParams; ++i) in >> value[i];
    if (!in) std::fprintf(stderr, "Bad line in %s: %s\n", path.c_str(), line.c_str()), std::exit(1);
    robots.push_back(p);
  }
  if (robots.empty()) std::fprintf(stderr, "No robots in %s\n", path.c_str()), std::exit(1);
  return robots;
}
