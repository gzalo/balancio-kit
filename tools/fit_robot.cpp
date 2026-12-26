// Fits RobotParams to recorded runs: replays the recorded duties for 0.45 s from many points of the runs, and
// searches for the robot that moves the same way. Prints lines for robots.txt.
//
//   clang++ -std=c++17 -O3 tools/fit_robot.cpp -o /tmp/fit_robot
//   /tmp/fit_robot runs.txt [seed] [seconds] [gear play in rad, if known]
//
// An error of 1 is 0.25 rad/s, 1.4 degrees or 0.12 g. Start several seeds at once and compare: parameters that
// differ between equally good fits are not known.
#include "robot.h"

#include <chrono>
#include <random>

struct Run {
  std::vector<double> lean, rate, duty, accel;
};

constexpr RobotParams kLow = {0.05, 8e-6, 2e-4, 0, 0, 0.001, 0, 0, 0.2, 15, 0, -0.03};
constexpr RobotParams kHigh = {0.5, 5e-4, 1e-2, 0.04, 0.35, 0.25, 0.16, 0.5, 8, 70, 0.35, 0.15};
constexpr int kWindow = 45;

double replay(const RobotParams &p, const Run &run, int start, double speed, int side, double best) {
  constexpr double kSample = 0.01, kStep = kSample / 10;
  Body body{run.lean[start], speed, run.rate[start]};
  Gear gear{speed / kRadius - body.rate, side * p.play};
  double error = 0;
  for (int i = 0; i < kWindow && error <= best; ++i) {
    const Body before = body;
    for (int j = 0; j < 10; ++j) {
      const int at = std::max(0.0, std::floor(start + i + j / 10.0 - p.delay / kSample));
      const double torque = gear.step(p, run.duty[at], body.speed / kRadius - body.rate, kStep);
      body.step(p, 2 * torque, 0, kStep);
    }
    const double accel = ((body.speed - before.speed) * std::cos(body.lean) +
                          p.sensorHeight * (body.rate - before.rate)) / kSample / kGravity - std::sin(body.lean);
    const int now = start + i + 1;
    const double e = (body.rate - run.rate[now]) / 0.25, f = (body.lean - run.lean[now]) / 0.025;
    const double g = (accel - run.accel[now]) / 0.12, square = e * e + f * f + std::min(g * g, 9.0);
    if (!(square < 1e9)) return 1e9;
    error += std::min(square, 30.0);
  }
  return error;
}

double cost(const RobotParams &p, const std::vector<Run> &runs, int offset) {
  double sum = 0;
  int windows = 0;
  for (const auto &run : runs) {
    for (int start = 20 + offset; start + kWindow + 1 < static_cast<int>(run.lean.size()); start += 190) {
      double best = 30 * kWindow; // The speed and the side of the gears aren't measured: take the best.
      for (const double dv : {0., -.08, .08, -.16, .16, -.26, .26, -.38, .38})
        for (const int side : {-1, 1})
          best = std::min(best, replay(p, run, start, kRadius * run.rate[start] + dv, side, best));
      sum += best / kWindow;
      ++windows;
    }
  }
  return sum / windows;
}

int main(int argc, char **argv) {
  std::ifstream file(argc > 1 ? argv[1] : "");
  int count = 0;
  file >> count;
  std::vector<Run> runs(std::max(count, 0));
  for (auto &run : runs) {
    int rows = 0;
    file >> rows;
    for (double a, b, c, d; rows > 0 && file >> a >> b >> c >> d; --rows) {
      run.lean.push_back(a), run.rate.push_back(b), run.duty.push_back(c), run.accel.push_back(d);
    }
  }
  if (!file || runs.empty()) {
    std::fprintf(stderr, "Usage: %s runs.txt [seed] [seconds] [gear play]\n", argv[0]);
    return 1;
  }
  std::mt19937 random(argc > 2 ? std::atoi(argv[2]) : 1);
  const double seconds = argc > 3 ? std::atof(argv[3]) : 45;
  std::uniform_real_distribution<double> uniform;
  std::normal_distribution<double> normal;
  const double *low = &kLow.stall, *high = &kHigh.stall;
  const auto limit = [&](RobotParams &p) {
    double *v = &p.stall;
    for (int i = 0; i < kParams; ++i) v[i] = std::max(low[i], std::min(v[i], high[i]));
    if (argc > 4) p.play = std::atof(argv[4]);
  };

  // Differential evolution.
  struct Member {
    double cost;
    RobotParams p;
  };
  std::vector<Member> members(36);
  for (auto &m : members) {
    double *v = &m.p.stall;
    for (int i = 0; i < kParams; ++i) v[i] = low[i] + (high[i] - low[i]) * uniform(random);
    m.p.motorInertia = kLow.motorInertia * std::pow(kHigh.motorInertia / kLow.motorInertia, uniform(random));
    m.p.bodyInertia = kLow.bodyInertia * std::pow(kHigh.bodyInertia / kLow.bodyInertia, uniform(random));
    limit(m.p);
    m.cost = cost(m.p, runs, 0);
  }
  const auto better = [](const Member &a, const Member &b) { return a.cost < b.cost; };
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < seconds) {
    for (auto &m : members) {
      const auto pick = [&] { return members[random() % members.size()].p; };
      const RobotParams a = pick(), b = pick();
      const RobotParams base =
          uniform(random) < 0.5 ? std::min_element(members.begin(), members.end(), better)->p : pick();
      Member trial = m;
      const double scale = 0.4 + 0.5 * uniform(random);
      for (int i = 0; i < kParams; ++i) {
        if (uniform(random) > 0.8) continue;
        (&trial.p.stall)[i] = (&base.stall)[i] + scale * ((&a.stall)[i] - (&b.stall)[i]) +
                              (high[i] - low[i]) * 0.003 * normal(random);
      }
      limit(trial.p);
      trial.cost = cost(trial.p, runs, 0);
      if (trial.cost < m.cost) m = trial;
    }
  }
  const Member best = *std::min_element(members.begin(), members.end(), better);
  std::printf("# error %.3f, at other points of the runs %.3f\n", best.cost, cost(best.p, runs, 94));
  for (int i = 0; i < kParams; ++i) std::printf("%.4g ", (&best.p.stall)[i]);
  std::puts("");
}
