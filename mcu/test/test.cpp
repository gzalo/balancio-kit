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
    board.sample = {0, 0, std::cos(lean), -std::sin(lean), lean};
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
  r.board.imuWorks = false;
  r.wait(150);
  assert(!r.runner.enabled() && !r.board.motors.on);
  r.press(100);
  assert(!r.runner.enabled());
}

void testSelect() {
  Rig r;
  r.wait(100);
  balancio::Balancer &balancer = r.plugins.balancer;
  const auto using_ = [&](balancio::control::Controller &c, balancio::state::Estimator &e) {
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
  balancio::control::Pid pid;
  pid.driveCommand = {0, 0.2f};
  const auto duty = pid.step({}, {}, {});
  assert(duty.left == -0.2f && duty.right == 0.2f);
}

void testRoute() {
  balancio::PathTracker path;
  path.reset(1);
  auto route = path.square(0.5f);
  assert(!path.isMoving()); // Not before drive()
  route.drive();
  float turned = 0;
  for (float s = 0; s < route.length(); s += 0.001f) turned += 0.001f * path.curvature(s);
  assert(std::fabs(turned - 2 * 3.1416f) < 0.02f);

  path.straight(-0.2f).drive(); // Replaces the square, corners included
  assert(path.curvature(0.2f) == 0);
  float distance = 0;
  while (path.isMoving()) {
    path.update({});
    distance += path.targetSpeed() * balancio::kSamplePeriod;
  }
  assert(std::fabs(distance + 0.2f) < 0.005f);
}

// The example of mcu/lib/balancio/README.md
class LeanController : public balancio::control::Controller {
public:
  LeanController() : Controller("lean") {}

  void start() override {}

  balancio::MotorCommand step(const balancio::RobotState &state, const balancio::PathTracker &,
                              const balancio::CommandHistory &) override {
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
  balancio::state::Dmp sameEstimatorName;
  balancio::Balancer empty;
  assert(!balancer.add(sameName, plugins.kalmanFitted) && !balancer.add(sameEstimatorName));
  assert(!empty.add(plugins.lqr, plugins.dmp) && empty.setups().empty() && empty.estimators().empty()); // No speed
}

int main() {
  testButton();
  testFall();
  testLostImu();
  testSelect();
  testSigns();
  testOwnController();
  testRoute();
  std::puts("All passed.");
}
