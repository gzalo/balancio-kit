#pragma once

#include <balancio/controllers/pid.h>

#include "ble.h"
#include "runner.h"

// What is asked over BLE: driving with the PID controller, and tuning it. A tuning session ends, with the
// motors off and the previous gains back, if anything goes wrong.
class Remote {
public:
  Remote(Board &board, balancio::Balancer &balancer, balancio::PidController &pid, Runner &runner)
      : board_(board), balancer_(balancer), pid_(pid), runner_(runner) {}

  void begin();                // Loads the saved gains
  void update(uint32_t now);   // Before Runner::update()
  void report(uint32_t now);   // After it
  void clearCommand();         // Stand upright
  float wantedLean() const { return pid_.command.lean; }

private:
  struct Session {
    bool active = false;
    bool pulsing = false;
    uint32_t connection = 0;
    uint32_t heartbeat = 0;
    uint32_t pulseStart = 0;
    uint32_t saturatedSince = 0;
    balancio::PidGains previous{};
  };

  void checkSession(uint32_t now);
  void serve(uint32_t now);
  TuneResult handle(const TuneCommand &command, uint32_t now);
  void endSession();
  void abortSession(const char *reason, uint32_t now);
  uint8_t flags(uint32_t now) const;
  float leanError() const { return runner_.sample().dmpLean; }

  Board &board_;
  balancio::Balancer &balancer_;
  balancio::PidController &pid_;
  Runner &runner_;
  Session session_;
  uint32_t lastConnection_ = 0, lastTelemetry_ = 0;
};
