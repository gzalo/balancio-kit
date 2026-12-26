// Checks on a computer what decides whether the motors turn: the button, falls, a lost IMU and the choice of
// controller and estimator. Run it with make test.
#undef NDEBUG
#include <balancio/plugins.h>

#include <cassert>
#include <cstdio>
#include <string>

#include "runner.h"

uint32_t fakeMillis = 1000;
FakeSerial Serial;

struct Rig {
  Board board;
  balancio::Plugins plugins;
  Runner runner{board, plugins.balancer, plugins.mpc};

  void wait(int ms) {
    for (int i = 0; i < ms / 10; ++i) {
      fakeMillis += 10;
      runner.read(fakeMillis);
      runner.update(fakeMillis);
    }
  }
  void press(int ms) {
    board.down = true;
    wait(ms);
    board.down = false;
    wait(100);
  }
  void tilt(float lean) {
    board.imu.reading = {0, 0, std::cos(lean), -std::sin(lean), lean};
    wait(6000); // The filter follows slowly
  }
  std::string controller() { return plugins.balancer.controller().name(); }
};

void testButton() {
  Rig r;
  r.wait(200);
  assert(!r.runner.enabled() && !r.board.motors.on && r.controller() == "lqr");
  r.press(200);
  assert(r.runner.enabled() && r.board.motors.on);
  r.board.down = true;
  r.wait(60);
  assert(!r.board.motors.on); // At once, not on release
  r.wait(2000);
  assert(!r.board.leds.green.lit); // Stopping isn't a hold
  r.board.down = false;
  r.wait(300);
  assert(!r.runner.enabled() && r.board.saved == 1);
  r.board.down = true;
  r.wait(1200);
  assert(r.board.leds.green.lit && !r.board.motors.on);
  r.board.down = false;
  r.wait(100);
  assert(r.board.motors.on && !r.board.leds.green.lit && r.controller() == "mpc" && !r.plugins.balancer.path().isMoving());
  r.wait(8000);
  assert(r.plugins.balancer.path().isMoving()); // The square
  r.press(100);
  r.press(100);
  assert(r.board.motors.on && r.controller() == "lqr"); // Back to normal
  r.wait(9000);
  assert(!r.plugins.balancer.path().isMoving());
}

void testFall() {
  Rig r;
  r.wait(200);
  r.press(100);
  r.tilt(0.7f);
  assert(!r.runner.enabled() && !r.board.motors.on);
  r.tilt(0);
  assert(!r.board.motors.on); // Needs the button
  r.tilt(0.3f);
  r.press(100);
  assert(!r.board.motors.on); // Too tilted to start
  r.tilt(0);
  assert(r.runner.use(r.plugins.pid, r.plugins.dmp));
  r.press(100);
  r.tilt(0.7f);
  assert(r.runner.enabled() && !r.board.motors.on && r.runner.hasFallen());
  r.tilt(0);
  assert(r.board.motors.on); // The PID resumes by itself
}

void testLostImu() {
  Rig r;
  r.press(100);
  assert(r.board.motors.on);
  r.board.imu.works = false;
  r.wait(150);
  assert(!r.runner.enabled() && !r.board.motors.on);
  r.press(100);
  assert(!r.runner.enabled());
}

// The runner passes the board's readings to the balancer, and its commands to the board, without mixing them up.
void testBoardToBalancer() {
  Rig r;
  r.board.imu.reading = {1, 2, 3, 4, 5};
  r.wait(10);
  const balancio::estimation::ImuSample sample = r.runner.sample();
  assert(sample.leanRate == 1 && sample.turnRate == 2 && sample.accelUp == 3 && sample.accelForward == 4);
  assert(sample.dmpLean == 5);

  Rig turning;
  assert(turning.runner.use(turning.plugins.pid, turning.plugins.dmp));
  turning.plugins.pid.driveCommand = {0, 0.2f}; // To the left: the right wheel is faster
  turning.press(100);
  assert(turning.board.motors.left == -0.2f && turning.board.motors.right == 0.2f);
}

void testPowerButton() {
  Rig r;
  r.press(100);
  r.board.powerDown = true;
  r.wait(500);
  r.board.powerDown = false;
  r.wait(500);
  assert(r.board.motors.on && !r.board.off); // A short press does nothing
  r.board.powerDown = true;
  r.wait(1200);
  assert(r.board.off && !r.board.motors.on && r.board.saved == 1); // Motors first, and the run isn't lost

  Rig starting;
  starting.board.powerDown = true; // Still down from switching on
  starting.board.powerButton.reset(true, fakeMillis);
  starting.wait(5000);
  assert(!starting.board.off);
}

void testBattery() {
  // The same command with a full battery, with and without the correction. The PID gives it at once.
  const auto duty = [](float volts, bool correct) {
    Rig r;
    r.board.battery.now = volts;
    r.runner.begin();
    assert(r.runner.correctBattery(correct) == (volts > 2));
    assert(r.runner.use(r.plugins.pid, r.plugins.dmp));
    r.plugins.pid.driveCommand = {0, 0.2f};
    r.press(100);
    assert(r.runner.command().right == 0.2f); // The estimators and the models see the uncorrected one
    return r.board.motors.right;
  };
  assert(duty(8.4f, false) == 0.2f && duty(0.57f, true) == 0.2f); // Off, or not measured: as it was
  assert(std::fabs(duty(8.4f, true) * 8.4f - 0.2f * 7.6f) < 1e-4f); // The same volts at the motor
  assert(std::fabs(duty(7.0f, true) * 7.0f - 0.2f * 7.6f) < 1e-4f);
  assert(duty(4.7f, true) < 0.26f); // USB alone: limited

  Rig r;
  r.board.battery.now = 8;
  r.runner.begin();
  assert(!r.runner.correctsBattery() && r.runner.correctBattery(true)); // Off at first
  Runner restarted{r.board, r.plugins.balancer, r.plugins.mpc};
  restarted.begin();
  assert(restarted.correctsBattery()); // Saved
  r.press(100);
  assert(!r.runner.correctBattery(false)); // Not while running
}

void testSelect() {
  Rig r;
  r.wait(100);
  balancio::Balancer &balancer = r.plugins.balancer;
  const auto using_ = [&](balancio::control::Controller &c, balancio::estimation::Estimator &e) {
    return &balancer.controller() == &c && &balancer.estimator() == &e;
  };
  assert(balancer.use(r.plugins.mpc) && using_(r.plugins.mpc, r.plugins.kalmanModel));
  assert(balancer.select("mpc", "kalman-fitted") && using_(r.plugins.mpc, r.plugins.kalmanFitted));
  assert(!r.runner.use(r.plugins.mpc, r.plugins.dmp) && !balancer.select("lqr", "dmp")); // No speed
  assert(!balancer.select("lqr", "none") && !balancer.select("none"));
  assert(using_(r.plugins.mpc, r.plugins.kalmanFitted)); // Unchanged
  assert(r.runner.use(r.plugins.pid, r.plugins.kalmanModel));
  r.press(100);
  assert(r.board.motors.on && !r.runner.use(r.plugins.lqr, r.plugins.kalmanFitted)); // Not while running
}

void testSigns() {
  // Leaning forward drives both wheels forward; a turn to the left makes the right wheel faster.
  for (const char *name : {"lqr", "mpc", "pid"}) {
    balancio::Plugins p;
    assert(p.balancer.select(name));
    const float lean = 0.15f;
    p.balancer.sense({0, 0, std::cos(lean), -std::sin(lean), lean});
    p.balancer.start();
    float sum = 0;
    for (int i = 0; i < 2; ++i) { // The MPC's dither cancels over two samples
      const auto duty = p.balancer.step();
      sum += duty.left + duty.right;
    }
    assert(sum > 0.1f);
  }
  balancio::control::Pid pid{balancio::Robot().pid};
  pid.driveCommand = {0, 0.2f};
  const auto duty = pid.step({}, {}, {});
  assert(duty.left == -0.2f && duty.right == 0.2f);
}

float driveToEnd(balancio::guidance::Tracker &tracker) {
  float distance = 0;
  while (tracker.isMoving()) {
    tracker.update({});
    distance += tracker.targetSpeed() * balancio::kSamplePeriod;
  }
  return distance;
}

float headingAtEnd(const balancio::guidance::Path &path) {
  float heading = 0;
  for (float s = 0; s < path.length(); s += 0.001f) heading += 0.001f * path.curvature(s);
  return heading;
}

// The example of mcu/lib/balancio/README.md
class Circle : public balancio::guidance::Path {
public:
  explicit Circle(float radius) : radius_(radius) {}
  float length() const override { return 6.2832f * radius_; }
  float curvature(float) const override { return 1 / radius_; }

private:
  float radius_;
};

void testGuidance() {
  using namespace balancio::guidance;
  assert(std::fabs(headingAtEnd(Square(0.5f)) - 6.2832f) < 0.02f);
  assert(std::fabs(headingAtEnd(Square(0.1f)) - 6.2832f) < 0.02f); // Too small: the smallest one

  const Figure8 eight(1);
  float heading = 0, x = 0, y = 0, farthest = 0;
  for (float s = 0; s < eight.length(); s += 0.001f) {
    heading += 0.001f * eight.curvature(s);
    x += 0.001f * std::cos(heading), y += 0.001f * std::sin(heading);
    farthest = std::max(farthest, std::hypot(x, y));
  }
  assert(std::fabs(heading) < 0.01f && std::hypot(x, y) < 0.01f); // It closes
  assert(std::fabs(farthest - 0.5f) < 0.01f);                     // Each loop is half of it
  assert(eight.curvature(0.1f) > 0 && eight.curvature(eight.length() - 0.1f) < 0); // Left first

  Tracker tracker;
  tracker.reset(1);
  auto route = tracker.square(0.5f);
  assert(!tracker.isMoving()); // Not before drive()
  route.drive();
  assert(tracker.isMoving());
  tracker.straight(-0.2f).drive(); // Replaces the square
  assert(std::fabs(driveToEnd(tracker) + 0.2f) < 0.005f);

  tracker.reset(0.5f); // The estimator sees twice the real distance
  tracker.follow(Circle(0.3f)).drive();
  auto ahead = tracker.lookAhead();
  for (int i = 0; i < 500; ++i) ahead.advance();
  assert(std::fabs(ahead.turnRate - 0.5f * ahead.speed / 0.3f) < 0.001f);
  assert(std::fabs(driveToEnd(tracker) - 2 * 6.2832f * 0.3f) < 0.01f);
}

// The example of mcu/lib/balancio/README.md
class LeanController : public balancio::control::Controller {
public:
  LeanController() : Controller("lean") {}

  void start() override {}

  balancio::control::MotorCommand step(const balancio::RobotState &state, const balancio::guidance::Tracker &,
                                       const balancio::control::CommandHistory &) override {
    const float duty = 3.0f * state.leanFromBalance + 0.1f * state.leanRate;
    return {duty, duty};
  }
};

struct MyPlugins : balancio::Plugins {
  LeanController lean;
  MyPlugins() { balancer.add(lean, kalmanFitted); }
};

void testOwnController() {
  MyPlugins plugins;
  balancio::Balancer &balancer = plugins.balancer;
  assert(&balancer.controller() == &plugins.lqr && balancer.setups().size() == 4 && balancer.estimators().size() == 3);
  assert(balancer.select("lean") && &balancer.controller() == &plugins.lean);
  balancer.sense({0, 0, std::cos(0.1f), -std::sin(0.1f), 0.1f});
  assert(balancer.canStart());
  balancer.start();
  const auto command = balancer.step();
  assert(command.left > 0.1f && command.left == command.right);

  LeanController sameName;
  balancio::estimation::Dmp sameEstimatorName;
  balancio::Balancer empty;
  assert(!balancer.add(sameName, plugins.kalmanFitted) && !balancer.add(sameEstimatorName));
  assert(!empty.add(plugins.lqr, plugins.dmp) && empty.setups().empty() && empty.estimators().empty()); // No speed
}

// The example of mcu/lib/balancio/README.md
class GyroEstimator : public balancio::estimation::Estimator {
public:
  GyroEstimator() : Estimator("gyro", {false}) {} // Traits: it doesn't estimate the speed

  void start() override { state_.heading = 0; }

  void update(const balancio::estimation::ImuSample &sample, const balancio::control::MotorCommand &) override {
    const float lean = state_.leanFromVertical + sample.leanRate * balancio::kSamplePeriod;
    state_.leanFromVertical = state_.leanFromBalance = lean + 0.01f * (-sample.accelForward - lean);
    state_.leanRate = sample.leanRate;
    state_.turnRate = sample.turnRate;
    state_.heading += sample.turnRate * balancio::kSamplePeriod;
  }

  balancio::RobotState state() const override { return state_; }

private:
  balancio::RobotState state_;
};

// Writes down how the balancer calls it.
class Recorder : public GyroEstimator {
public:
  std::string calls;
  float acting = 0;

  void start() override { calls += 's'; }
  void update(const balancio::estimation::ImuSample &sample, const balancio::control::MotorCommand &command) override {
    GyroEstimator::update(sample, command);
    calls += 'u', acting = command.left;
  }
  void learnAtRest(const balancio::estimation::ImuSample &) override { calls += 'r'; }
  void learnFromPath(float) override { calls += 'p'; }
};

void testOwnEstimator() {
  balancio::Plugins plugins;
  balancio::Balancer &balancer = plugins.balancer;
  GyroEstimator gyro;
  assert(balancer.add(gyro) && balancer.use(plugins.pid, gyro) && !balancer.use(plugins.lqr, gyro)); // No speed
  for (int i = 0; i < 1000; ++i) balancer.sense({0, 0, std::cos(0.1f), -std::sin(0.1f), 0});
  assert(std::fabs(balancer.state().leanFromVertical - 0.1f) < 0.001f);

  balancio::Plugins others;
  Recorder recorder;
  assert(others.balancer.add(recorder));
  const balancio::estimation::ImuSample sample{0, 0, std::cos(0.1f), -std::sin(0.1f), 0.1f};
  others.balancer.sense(sample);
  others.balancer.start();
  const float first = others.balancer.step().left;
  assert(recorder.calls == "rusp" && first != 0); // The LQR follows a path
  for (int i = 1; i <= balancio::kMotorDelaySamples + 1; ++i) {
    others.balancer.sense(sample);
    assert(recorder.acting == (i > balancio::kMotorDelaySamples ? first : 0)); // Only once it reaches the wheels
    others.balancer.step();
  }
  others.balancer.stop();
  recorder.calls.clear();
  assert(others.balancer.use(others.pid));
  others.balancer.sense(sample);
  others.balancer.start();
  others.balancer.step();
  assert(recorder.calls == "rus"); // The PID doesn't
}

void testLqrDelay() {
  // The robot hasn't felt the first command yet, so the second one goes further.
  const balancio::Robot robot;
  balancio::control::Lqr lqr{robot, robot.lqr};
  lqr.start();
  balancio::RobotState leaning;
  leaning.leanFromBalance = 0.1f;
  const float first = lqr.step(leaning, {}, {}).left;
  assert(lqr.step(leaning, {}, {}).left > 1.2f * first);
}

// A robot with other numbers reaches every controller and estimator that uses them.
void testOtherRobot() {
  const auto firstDuty = [](const balancio::Robot &robot, const char *name) {
    balancio::Plugins p{robot};
    assert(p.balancer.select(name));
    p.balancer.sense({0, 0, std::cos(0.1f), -std::sin(0.1f), 0.1f});
    p.balancer.start();
    return p.balancer.step().left;
  };
  const balancio::Robot original;
  const auto changes = [&](const char *name, auto change) {
    balancio::Robot robot;
    change(robot);
    return firstDuty(robot, name) != firstDuty(original, name);
  };
  assert(changes("lqr", [](auto &r) { r.lqr.lean *= 1.1f; }) && changes("mpc", [](auto &r) { r.mpc.dither = 0; }));
  assert(changes("pid", [](auto &r) { r.pid.kp *= 0.9f; }));
  assert(changes("lqr", [](auto &r) { r.kalmanFitted.initialBalanceLean = 0; }));
  assert(changes("mpc", [](auto &r) { r.kalmanModel.initialBalanceLean = 0; }));
  assert(!changes("mpc", [](auto &r) { r.lqr.lean *= 1.1f, r.kalmanFitted.initialBalanceLean = 0; }));

  // Larger wheels turn slower at the same speed, so they need less duty.
  balancio::RobotModel large = original;
  large.wheelRadius *= 2;
  assert(std::fabs(large.dutyPerSpeed() - original.dutyPerSpeed() / 2) < 1e-6f);
  assert(large.gearFriction(1, 0.01f, 0) < original.gearFriction(1, 0.01f, 0));
}

int main() {
  testButton();
  testFall();
  testLostImu();
  testBoardToBalancer();
  testPowerButton();
  testBattery();
  testSelect();
  testSigns();
  testOwnController();
  testOwnEstimator();
  testLqrDelay();
  testOtherRobot();
  testGuidance();
  std::puts("All passed.");
}
