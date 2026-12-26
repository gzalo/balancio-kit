#include <Arduino.h>
#include <board/board.h>

#include "console.h"
#include "plugins/app_plugins.h"
#include "remote.h"
#include "runner.h"

namespace {
Board board;
AppPlugins plugins;
Runner runner(board, plugins.balancer, plugins.mpc);
Remote remote(board, plugins.balancer, plugins.pid, runner);
Console console(board, plugins.balancer, runner, remote);
} // namespace

void setup() {
  Serial.begin(115200, SERIAL_8N1);
  board.begin();
  runner.begin();
  remote.begin();
  Serial.println("Balancio ready.");
  console.help();
}

void loop() {
  if (!board.tick()) {
    return;
  }

  const uint32_t now = millis();
  runner.read(now);   // IMU and button
  remote.update(now); // Bluetooth, which may stop the motors
  runner.update(now); // Balance
  remote.report(now);
  board.leds.red.set(runner.enabled() && runner.hasFallen());
  console.update(now);
}
