// Balances every robot of a file with the firmware's own BalanceController.
//
//   clang -O2 -Imcu/pid/include -c mcu/pid/src/mpc_model.c -o /tmp/mpc_model.o
//   clang++ -std=c++17 -O2 -Imcu/pid/include tools/simulate.cpp /tmp/mpc_model.o -o /tmp/simulate
//   /tmp/simulate tools/robots.txt mpc|lqr [seconds] [shove in rad/s, every 4 s]
//   /tmp/simulate tools/robots.txt mpc|lqr square [side in m] [prefix of files for the paths]
#include "balance.h"
#include "robot.h"

#include <random>

struct Result {
  bool fell = false;
  double rock = 0, rate = 0, wander = 0; // Mean lean range over 4 s [deg], its rate [deg/s], path range [m]
};

// Follows a square from 5 s on, and writes "x y heading" [m, rad] every 0.1 s.
struct SquareResult {
  bool fell = false;
  double worst = 0, mean = 0; // Distance to the path [m]
  double yaw = 0;             // Rms heading error to the reference [deg]
  double width = 0;           // Of the driven path, mean of both directions [m]
  double finish = 0;          // Distance from the end to the start [m]
  double heading = 0;         // At the end, from the start [deg]
  double scale = 0;           // Real distance per estimated distance, before the correction
};

Result balance(const RobotParams &p, bool predictive, double seconds, double shove, double side = 0,
               SquareResult *square = nullptr, FILE *out = nullptr) {
  constexpr double kSample = 0.01, kStep = kSample / 20;
  std::mt19937 random(1);
  std::normal_distribution<double> noise;
  const double delay = p.delay + (predictive ? 0.004 : 0); // The MPC takes about 4 ms on the ESP32.
  BalanceController controller;
  Mpc mpc;
  Body body;
  body.lean = p.balanceLean + 0.05; // Starting balanced would hide the rocking.
  Gear gears[2];
  double px = 0, py = 0, heading = 0, x0 = 0, y0 = 0, heading0 = 0, driven = 0, estimated = 0;
  int samples = 0;
  double left = 0, right = 0, bottom = 0, top = 0;
  std::vector<std::pair<double, double>> wanted;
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
    if (square && i == 500) {
      controller.square(side);
      double wx = 0, wy = 0, wh = 0;
      for (double s = 0; s < controller.lap(); s += 0.002) {
        wanted.push_back({wx, wy});
        wh += 0.002 * controller.curvature(s + 0.001);
        wx += 0.002 * std::cos(wh);
        wy += 0.002 * std::sin(wh);
      }
      x0 = px, y0 = py, heading0 = heading;
    }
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
      px += kStep * body.speed * std::cos(heading);
      py += kStep * body.speed * std::sin(heading);
      heading += kStep * yawRate;
      yawRate += kStep * kTrack / 2 / kRadius * (torque[1] - torque[0]) / 4e-4;
    }
    forwardAccel = (body.speed - before.speed) / kSample;
    rateAccel = (body.rate - before.rate) / kSample;
    if (!(std::fabs(body.lean) < BalanceController::kFallLean)) {
      result.fell = true;
      if (square) square->fell = true;
      return result;
    }
    if (square && i >= 500) {
      const double dx = px - x0, dy = py - y0, c = std::cos(heading0), s = std::sin(heading0);
      const double ax = c * dx + s * dy, ay = c * dy - s * dx;
      double away = 1e9;
      for (const auto &w : wanted) away = std::min(away, std::hypot(ax - w.first, ay - w.second));
      square->yaw += std::pow(controller.headingError() * 57.3, 2);
      square->worst = std::max(square->worst, away);
      square->mean += away;
      left = std::min(left, ax), right = std::max(right, ax), bottom = std::min(bottom, ay), top = std::max(top, ay);
      ++samples;
      driven += kSample * body.speed;
      estimated += kSample * controller.speed();
      if (out && i % 10 == 0) std::fprintf(out, "%.4f %.4f %.4f\n", ax, ay, heading - heading0);
      if (!controller.moving()) {
        square->mean /= samples;
        square->yaw = std::sqrt(square->yaw / samples);
        square->finish = std::hypot(ax, ay);
        square->width = (right - left + top - bottom) / 2;
        square->heading = (heading - heading0) * 57.3 - 360;
        square->scale = driven / estimated;
        return result;
      }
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
  double mean = 0, squares = 0;
  for (const double r : rates) mean += r / rates.size();
  for (const double r : rates) squares += (r - mean) * (r - mean) / rates.size();
  result.rate = std::sqrt(squares) * 57.3;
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
  if (argc > 3 && std::string(argv[3]) == "square") {
    const double side = argc > 4 ? std::atof(argv[4]) : 0.5;
    const auto robots = loadRobots(argv[1]);
    SquareResult sum;
    int falls = 0;
    for (size_t i = 0; i < robots.size(); ++i) {
      FILE *out = argc > 5 ? std::fopen((argv[5] + std::to_string(i) + ".txt").c_str(), "w") : nullptr;
      SquareResult r;
      balance(robots[i], kind == "mpc", 300, 0, side, &r, out);
      if (out) std::fclose(out);
      if (r.fell) {
        ++falls;
        std::puts("fell");
        continue;
      }
      std::printf("off the square by %.3f m, at worst %.3f, and by %.1f deg; ends %.3f m and %.1f deg from the start; scale %.2f\n",
                  r.mean, r.worst, r.yaw, r.finish, r.heading, r.scale);
      sum.width += r.width, sum.mean += r.mean, sum.worst += r.worst, sum.yaw += r.yaw, sum.finish += r.finish, sum.scale += r.scale;
    }
    const double n = std::max<double>(robots.size() - falls, 1);
    std::printf("%d of %zu fell; on average %.3f m wide, off by %.3f m, at worst %.3f, and by %.1f deg, ends %.3f m away, scale %.2f\n", falls,
                robots.size(), sum.width / n, sum.mean / n, sum.worst / n, sum.yaw / n, sum.finish / n, sum.scale / n);
    return 0;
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
