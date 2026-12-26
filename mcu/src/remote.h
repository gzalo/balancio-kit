#pragma once

#include <balancio/control/pid.h>

#include "ble.h"
#include "runner.h"

/// Does what a computer asks over Bluetooth: drive with the PID controller (pc/control.py), or tune its gains
/// (pc/pid_tuner.py). ble.h has the packets.
///
/// A tuning session needs the PID running and upright. While it lasts the robot ignores the driver. If
/// anything goes wrong, such as a fall, a lost connection or a silent tuner, it stops the motors and puts the
/// gains from before back.
class Remote {
public:
  Remote(Board &board, balancio::Balancer &balancer, balancio::control::Pid &pid, Runner &runner)
      : board_(board), balancer_(balancer), pid_(pid), runner_(runner) {}

  /// Starts Bluetooth, and loads the PID gains saved on the board.
  void begin();

  /// Handles what came in. Call it between Runner::read() and Runner::update().
  void update(uint32_t now);

  /// Sends the telemetry, 25 times a second. Call it after Runner::update().
  void report(uint32_t now);

  /// Forgets the driver's last command: stand still.
  void clearCommand();

  /// The lean the driver or the tuner asks for [rad].
  float wantedLean() const { return pid_.driveCommand.lean; }

private:
  struct Session {
    bool active = false;
    bool pulsing = false;
    uint32_t connection = 0;
    uint32_t heartbeat = 0;
    uint32_t pulseStart = 0;
    uint32_t saturatedSince = 0;
    balancio::control::PidGains previous{};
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
  balancio::control::Pid &pid_;
  Runner &runner_;
  Session session_;
  uint32_t lastConnection_ = 0, lastTelemetry_ = 0;
};
