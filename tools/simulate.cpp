// Balances every robot of a file with the firmware's own controllers and estimators (mcu/src/plugins/app_plugins.h).
//
//   make simulate
//   build/simulate tools/robots.txt all [seconds] [shove in rad/s, every 4 s]     compares the controllers
//   build/simulate tools/robots.txt <controller>[/<estimator>] [seconds] [shove]  every robot
//   build/simulate tools/robots.txt <controller>[/<estimator>] square|figure8 [size in m] [prefix of files for the paths]
#include "plugins/app_plugins.h"

#include "robot.h"

#include <memory>
#include <random>

struct Result {
  bool fell = false;
  double rock = 0, rate = 0, wander = 0; // Mean lean range over 4 s [deg], its rate [deg/s], path range [m]
  // Of each estimator: rms error of the lean from the balance point [deg] and of the speed [m/s]
  std::vector<std::pair<double, double>> errors;
};

bool select(balancio::Balancer &balancer, const std::string &setup) {
  const size_t slash = setup.find('/');
  if (slash == std::string::npos) return balancer.select(setup.c_str());
  return balancer.select(setup.substr(0, slash).c_str(), setup.substr(slash + 1).c_str());
}

// Follows a path from 5 s on, and writes "x y heading" [m, rad] every 0.1 s.
struct PathResult {
  bool fell = false;
  double worst = 0, mean = 0; // Distance to the path [m]
  double yaw = 0;             // Rms heading error to the reference [deg]
  double width = 0;           // Of the driven path, mean of both directions [m]
  double size = 0;            // The same, per width of the path it should follow
  double finish = 0;          // Distance from the end to the start [m]
  double heading = 0;         // At the end, from the start [deg]
  double scale = 0;           // Real distance per estimated distance, before the correction
};

Result balance(const RobotParams &p, const std::string &setup, double seconds, double shove,
               std::shared_ptr<const balancio::guidance::Path> route = nullptr, PathResult *drive = nullptr, FILE *out = nullptr) {
  constexpr double kSample = 0.01, kStep = kSample / 20;
  std::mt19937 random(1);
  std::normal_distribution<double> noise;
  AppPlugins plugins;
  balancio::Balancer &balancer = plugins.balancer;
  select(balancer, setup);
  const double delay = p.delay + balancer.traits().computeTime;
  Body body;
  body.lean = p.balanceLean + 0.05; // Starting balanced would hide the rocking.
  Gear gears[2];
  double px = 0, py = 0, heading = 0, x0 = 0, y0 = 0, heading0 = 0, driven = 0, estimated = 0, turned = 0;
  int samples = 0;
  double left = 0, right = 0, bottom = 0, top = 0;
  std::vector<std::pair<double, double>> wanted;
  double x = 0, yawRate = 0, push = 0, forwardAccel = 0, rateAccel = 0;
  std::vector<double> sent[2] = {std::vector<double>(12, 0.0), std::vector<double>(12, 0.0)};
  std::vector<double> leans, rates, path;
  Result result;
  auto &errors = result.errors;
  errors.resize(balancer.estimators().size());
  auto estimates = errors;
  for (int i = 0; i < seconds / kSample; ++i) {
    const double up = std::cos(body.lean) +
                      (forwardAccel * std::sin(body.lean) - p.sensorHeight * body.rate * body.rate) / kGravity;
    const double forward = -std::sin(body.lean) +
                           (forwardAccel * std::cos(body.lean) + p.sensorHeight * rateAccel) / kGravity;
    balancio::estimation::ImuSample imu;
    imu.leanRate = body.rate + 0.012 * noise(random);
    imu.turnRate = yawRate + 0.012 * noise(random);
    imu.accelUp = up + 0.01 * noise(random);
    imu.accelForward = forward + 0.01 * noise(random);
    imu.dmpLean = body.lean; // shortcut: exact, model its overshoot in motion before trusting "dmp" here.
    balancer.sense(imu);
    if (i == 0) balancer.start();
    if (shove != 0 && i % 400 == 399) body.rate += i % 800 == 399 ? shove : -shove;
    if (route && i == 500) {
      balancer.path().follow(route).drive();
      double wx = 0, wy = 0, wh = 0;
      for (double s = 0; s < route->length(); s += 0.002) {
        wanted.push_back({wx, wy});
        wh += 0.002 * route->curvature(s + 0.001);
        wx += 0.002 * std::cos(wh);
        wy += 0.002 * std::sin(wh);
      }
      turned = std::round(wh * 57.3 / 360) * 360;
      x0 = px, y0 = py, heading0 = heading;
    }
    const auto duty = balancer.step();
    sent[0].push_back(duty.left);
    sent[1].push_back(duty.right);
    const Body before = body;
    for (size_t e = 0; e < errors.size(); ++e) {
      const auto &estimator = *balancer.estimators()[e];
      const auto state = estimator.state();
      estimates[e] = {state.leanFromBalance * 57.3, state.speed * estimator.traits().distanceScale};
    }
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
    if (!(std::fabs(body.lean) < balancer.traits().maxLean)) {
      result.fell = true;
      if (drive) drive->fell = true;
      return result;
    }
    if (route && i >= 500) {
      const double dx = px - x0, dy = py - y0, c = std::cos(heading0), s = std::sin(heading0);
      const double ax = c * dx + s * dy, ay = c * dy - s * dx;
      double away = 1e9;
      for (const auto &w : wanted) away = std::min(away, std::hypot(ax - w.first, ay - w.second));
      drive->yaw += std::pow((balancer.state().heading - balancer.path().targetHeading()) * 57.3, 2);
      drive->worst = std::max(drive->worst, away);
      drive->mean += away;
      left = std::min(left, ax), right = std::max(right, ax), bottom = std::min(bottom, ay), top = std::max(top, ay);
      ++samples;
      driven += kSample * body.speed;
      estimated += kSample * balancer.state().speed;
      if (out && i % 10 == 0) std::fprintf(out, "%.4f %.4f %.4f\n", ax, ay, heading - heading0);
      if (!balancer.path().isMoving()) {
        drive->mean /= samples;
        drive->yaw = std::sqrt(drive->yaw / samples);
        drive->finish = std::hypot(ax, ay);
        drive->width = (right - left + top - bottom) / 2;
        double wx0 = 0, wx1 = 0, wy0 = 0, wy1 = 0;
        for (const auto &w : wanted) {
          wx0 = std::min(wx0, w.first), wx1 = std::max(wx1, w.first);
          wy0 = std::min(wy0, w.second), wy1 = std::max(wy1, w.second);
        }
        drive->size = drive->width / ((wx1 - wx0 + wy1 - wy0) / 2);
        drive->heading = (heading - heading0) * 57.3 - turned;
        drive->scale = driven / estimated;
        return result;
      }
    }
    if (i < 500) continue;
    for (size_t e = 0; e < errors.size(); ++e) {
      errors[e].first += std::pow(estimates[e].first - (before.lean - p.balanceLean) * 57.3, 2);
      errors[e].second += std::pow(estimates[e].second - before.speed, 2);
    }
    leans.push_back(body.lean);
    rates.push_back(body.rate);
    path.push_back(x);
  }
  for (auto &e : errors) e = {std::sqrt(e.first / leans.size()), std::sqrt(e.second / leans.size())};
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

void summarize(const balancio::Balancer &balancer, const std::vector<RobotParams> &robots, const std::string &setup,
               double seconds, double shove, bool each) {
  int falls = 0;
  Result sum;
  sum.errors.resize(balancer.estimators().size());
  for (const auto &robot : robots) {
    const Result r = balance(robot, setup, seconds, shove);
    if (r.fell) {
      ++falls;
      if (each) std::puts("fell");
      continue;
    }
    if (each) std::printf("rocks %.2f deg at %.2f deg/s, wanders %.3f m\n", r.rock, r.rate, r.wander);
    sum.rock += r.rock, sum.rate += r.rate, sum.wander += r.wander;
    for (size_t e = 0; e < r.errors.size(); ++e)
      sum.errors[e].first += r.errors[e].first, sum.errors[e].second += r.errors[e].second;
  }
  const int stood = robots.size() - falls;
  std::printf("%d of %zu fell", falls, robots.size());
  if (stood > 0) {
    std::printf("; the others rock %.1f deg at %.0f deg/s and wander %.2f m on average", sum.rock / stood,
                sum.rate / stood, sum.wander / stood);
  }
  std::puts("");
  for (size_t e = 0; e < sum.errors.size() && stood > 0; ++e) {
    std::printf("  %s is off by %.2f deg", balancer.estimators()[e]->name(), sum.errors[e].first / stood);
    if (balancer.estimators()[e]->traits().estimatesSpeed) std::printf(" and %.3f m/s", sum.errors[e].second / stood);
    std::puts("");
  }
}

int main(int argc, char **argv) {
  const std::string kind = argc > 2 ? argv[2] : "";
  AppPlugins plugins;
  if (kind != "all" && !select(plugins.balancer, kind)) {
    std::fprintf(stderr, "Usage: %s robots.txt all|<controller>[/<estimator>] [seconds] [shove]\nControllers:", argv[0]);
    for (const auto &setup : plugins.balancer.setups()) std::fprintf(stderr, " %s", setup.controller->name());
    std::fprintf(stderr, "\nEstimators:");
    for (const auto *e : plugins.balancer.estimators()) std::fprintf(stderr, " %s", e->name());
    std::fprintf(stderr, "\nAn estimator without speed only suits a controller that follows no path.\n");
    return 1;
  }
  const std::string shape = argc > 3 ? argv[3] : "";
  if (shape == "square" || shape == "figure8") {
    if (kind == "all" || !plugins.balancer.traits().followsPath) {
      std::fprintf(stderr, "A path needs one controller, and one that can follow it.\n");
      return 1;
    }
    std::shared_ptr<const balancio::guidance::Path> route;
    if (shape == "square") {
      route = std::make_shared<balancio::guidance::Square>(argc > 4 ? std::atof(argv[4]) : 0.5);
    } else {
      route = std::make_shared<balancio::guidance::Figure8>(argc > 4 ? std::atof(argv[4]) : 1.0);
    }
    const auto robots = loadRobots(argv[1]);
    PathResult sum;
    int falls = 0;
    for (size_t i = 0; i < robots.size(); ++i) {
      FILE *out = argc > 5 ? std::fopen((argv[5] + std::to_string(i) + ".txt").c_str(), "w") : nullptr;
      PathResult r;
      balance(robots[i], kind, 300, 0, route, &r, out);
      if (out) std::fclose(out);
      if (r.fell) {
        ++falls;
        std::puts("fell");
        continue;
      }
      std::printf("off the path by %.3f m, at worst %.3f, and by %.1f deg; ends %.3f m and %.1f deg from the start; scale %.2f\n",
                  r.mean, r.worst, r.yaw, r.finish, r.heading, r.scale);
      sum.width += r.width, sum.size += r.size, sum.mean += r.mean, sum.worst += r.worst, sum.yaw += r.yaw, sum.finish += r.finish, sum.scale += r.scale;
    }
    const double n = std::max<double>(robots.size() - falls, 1);
    std::printf("%d of %zu fell; on average %.3f m wide (%.0f %% of the path), off by %.3f m, at worst %.3f, and by %.1f deg, ends %.3f m away, scale %.2f\n", falls,
                robots.size(), sum.width / n, 100 * sum.size / n, sum.mean / n, sum.worst / n, sum.yaw / n, sum.finish / n, sum.scale / n);
    return 0;
  }
  const double seconds = argc > 3 ? std::atof(argv[3]) : 25, shove = argc > 4 ? std::atof(argv[4]) : 0;
  if (seconds < 9) {
    std::fprintf(stderr, "Needs at least 9 s: the first 5 do not count.\n");
    return 1;
  }
  const auto robots = loadRobots(argv[1]);
  if (kind != "all") {
    summarize(plugins.balancer, robots, kind, seconds, shove, true);
    return 0;
  }
  for (const auto &setup : plugins.balancer.setups()) {
    std::printf("\n%s with %s: ", setup.controller->name(), setup.estimator->name());
    summarize(plugins.balancer, robots, setup.controller->name(), seconds, shove, false);
  }
}
