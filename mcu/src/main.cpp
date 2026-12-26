#include <Arduino.h>
#include <balancio/plugins.h>
#include <board/board.h>

#include "console.h"
#include "remote.h"
#include "runner.h"

namespace {
Board board;
balancio::Plugins plugins;
Runner runner(board, plugins.balancer);
Remote remote(board, plugins.balancer, plugins.pid, runner);
Console console(board, plugins.balancer, runner, remote);
} // namespace

void setup() {
  Serial.begin(115200, SERIAL_8N1);
  board.begin();
  remote.begin();
  Serial.println("Balancio ready.");
  console.help();
}

void loop() {
  if (!controlFlag) {
    return;
  }
  controlFlag = false;

  const uint32_t now = millis();
  runner.read(now);
  remote.update(now);
  runner.update(now);
  remote.report(now);
  board.leds.set(Led::kRed, runner.enabled() && runner.fallen());
  console.update(now);
}
