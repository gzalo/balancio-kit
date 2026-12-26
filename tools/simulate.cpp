// Balances every robot of a file with the firmware's own BalanceController.
//
//   clang -O2 -Imcu/pid/include -c mcu/pid/src/mpc_model.c -o /tmp/mpc_model.o
//   clang++ -std=c++17 -O2 -Imcu/pid/include tools/simulate.cpp /tmp/mpc_model.o -o /tmp/simulate
//   /tmp/simulate tools/robots.txt mpc|lqr [seconds] [shove in rad/s, every 4 s]
#include "balance.h"
#include "robot.h"

#include <random>

struct Result {
  bool fell = false;
  double rock = 0, rate = 0, wander = 0; // Mean lean range over 4 s [deg], its rate [deg/s], path range [m]
};

Result balance(const RobotParams &p, bool predictive, double seconds, double shove) {
  constexpr double kSample = 0.01, kStep = kSample / 20;
  std::mt19937 random(1);
  std::normal_distribution<double> noise;
  const double delay = p.delay + (predictive ? 0.004 : 0); // The MPC takes about 4 ms on the ESP32.
  BalanceController controller;
  Mpc mpc;
  Body body;
  body.lean = p.balanceLean + 0.05; // Starting balanced would hide the rocking.
  Gear gears[2];
  double x = 0, yawRate = 0, push = 0, forwardAccel = 0, rateAccel = 0;
  std::vector<double> sent[2] = {std::vector<double>(12, 0.0), std::vector<double>(12, 0.0)};
  std::vector<double> leans, rates, path;
  Result result;
  for (int i = 0; i < seconds / kSample; ++i) {
    const double up = std::cos(body.lean) +
                      (forwardAccel * std::sin(body.lean) - p.sensorHeight * body.rate * body.rate) / kGravity;
    const double forward = -std::sin(body.lean) +
                           (forwardAccel * std::cos(body.lean) + p.sensorHeight * rateAccel) / kGravity;
    controller.sense(body.rate + 0.012 * noise(random), yawRate + 0.012 * noise(random),
                     up + 0.01 * noise(random), forward + 0.01 * noise(random), false);
    if (i == 0) controller.reset(predictive);
    if (shove != 0 && i % 400 == 399) body.rate += i % 800 == 399 ? shove : -shove;
    const auto duty = controller.step(predictive ? &mpc : nullptr);
    sent[0].push_back(duty.left);
    sent[1].push_back(duty.right);
    const Body before = body;
    push = 0.97 * push + 1e-4 * noise(random);
    for (int j = 0; j < 20; ++j) {
      const int at = std::floor(sent[0].size() - 1 + j / 20.0 - delay / kSample);
      double torque[2];
      for (int side = 0; side < 2; ++side) {
        const double wheel = (body.speed + (side ? 1 : -1) * kTrack / 2 * yawRate) / kRadius - body.rate;
        torque[side] = gears[side].step(p, sent[side][at], wheel, kStep);
      }
      body.step(p, torque[0] + torque[1], push, kStep);
      x += kStep * body.speed;
      yawRate += kStep * kTrack / 2 / kRadius * (torque[1] - torque[0]) / 4e-4;
    }
    forwardAccel = (body.speed - before.speed) / kSample;
    rateAccel = (body.rate - before.rate) / kSample;
    if (!(std::fabs(body.lean) < BalanceController::kFallLean)) {
      result.fell = true;
      return result;
    }
    if (i < 500) continue;
    leans.push_back(body.lean);
    rates.push_back(body.rate);
    path.push_back(x);
  }
  const int windows = leans.size() / 400;
  for (int i = 0; i < windows; ++i) {
    const auto range = std::minmax_element(leans.begin() + i * 400, leans.begin() + (i + 1) * 400);
    result.rock += (*range.second - *range.first) * 57.3 / windows;
  }
  double mean = 0, square = 0;
  for (const double r : rates) mean += r / rates.size();
  for (const double r : rates) square += (r - mean) * (r - mean) / rates.size();
  result.rate = std::sqrt(square) * 57.3;
  const auto range = std::minmax_element(path.begin(), path.end());
  result.wander = *range.second - *range.first;
  return result;
}

int main(int argc, char **argv) {
  const std::string kind = argc > 2 ? argv[2] : "";
  if (kind != "mpc" && kind != "lqr") {
    std::fprintf(stderr, "Usage: %s robots.txt mpc|lqr [seconds] [shove]\n", argv[0]);
    return 1;
  }
  const double seconds = argc > 3 ? std::atof(argv[3]) : 25, shove = argc > 4 ? std::atof(argv[4]) : 0;
  if (seconds < 9) {
    std::fprintf(stderr, "Needs at least 9 s: the first 5 do not count.\n");
    return 1;
  }
  const auto robots = loadRobots(argv[1]);
  int falls = 0;
  Result sum;
  for (const auto &robot : robots) {
    const Result r = balance(robot, kind == "mpc", seconds, shove);
    if (r.fell) {
      ++falls;
      std::puts("fell");
      continue;
    }
    std::printf("rocks %.2f deg at %.2f deg/s, wanders %.3f m\n", r.rock, r.rate, r.wander);
    sum.rock += r.rock, sum.rate += r.rate, sum.wander += r.wander;
  }
  const int stood = robots.size() - falls;
  std::printf("%d of %zu fell", falls, robots.size());
  if (stood > 0) {
    std::printf("; the others rock %.1f deg at %.0f deg/s and wander %.2f m on average", sum.rock / stood,
                sum.rate / stood, sum.wander / stood);
  }
  std::puts("");
}
