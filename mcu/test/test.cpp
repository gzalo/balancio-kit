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
  Runner runner{board, plugins.balancer};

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
  assert(!r.board.leds.green); // Stopping isn't a hold
  r.board.down = false;
  r.wait(300);
  assert(!r.runner.enabled() && r.board.saved == 1);
  r.board.down = true;
  r.wait(1200);
  assert(r.board.leds.green && !r.board.motors.on);
  r.board.down = false;
  r.wait(100);
  assert(r.board.motors.on && !r.board.leds.green && r.controller() == "mpc" && !r.plugins.balancer.path().moving());
  r.wait(8000);
  assert(r.plugins.balancer.path().moving()); // The square
  r.press(100);
  r.press(100);
  assert(r.board.motors.on && r.controller() == "lqr"); // Back to normal
  r.wait(9000);
  assert(!r.plugins.balancer.path().moving());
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
  assert(r.runner.select("pid"));
  r.press(100);
  r.tilt(0.7f);
  assert(r.runner.enabled() && !r.board.motors.on && r.runner.fallen());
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
  assert(r.runner.select("mpc", "kalman-fitted") && r.plugins.balancer.estimator().name() == std::string("kalman-fitted"));
  assert(!r.runner.select("mpc", "dmp") && !r.runner.select("mpc", "none") && !r.runner.select("none"));
  assert(r.controller() == "mpc" && r.plugins.balancer.estimator().name() == std::string("kalman-fitted"));
  assert(r.runner.select("pid", "kalman-model"));
  r.press(100);
  assert(r.board.motors.on && !r.runner.select("lqr")); // Not while running
}

void testSigns() {
  // Leaning forward drives both wheels forward; a turn to the left makes the right wheel faster.
  for (const char *name : {"lqr", "mpc", "pid"}) {
    balancio::Plugins p;
    assert(p.balancer.select(name));
    const float lean = 0.15f;
    p.balancer.sense({0, 0, std::cos(lean), -std::sin(lean), lean}, true);
    p.balancer.start();
    float sum = 0;
    for (int i = 0; i < 2; ++i) { // The MPC's dither cancels over two samples
      const auto duty = p.balancer.step();
      sum += duty.left + duty.right;
    }
    assert(sum > 0.1f);
  }
  balancio::PidController pid;
  pid.command = {0, 0.2f};
  const auto duty = pid.step({}, {}, {});
  assert(duty.left == -0.2f && duty.right == 0.2f);
}

int main() {
  testButton();
  testFall();
  testLostImu();
  testSelect();
  testSigns();
  std::puts("All passed.");
}
