#pragma once

#include <balancio/control/pid.h>
#include <cstdint>

/// @file
/// The Bluetooth service: turns packets into commands and back. Remote decides what they do.
/// AGENTS.md describes the packets, which pc/control.py and pc/pid_tuner.py share.

/// From the driver.
using Motion = balancio::control::Pid::DriveCommand;

/// From the tuner.
struct TuneCommand {
  char opcode;              ///< One of R B H G E K S X
  uint8_t id;               ///< The reply repeats it
  uint32_t connection;      ///< Which one it came from, see bleConnection()
  balancio::control::PidGains gains; ///< Only for G
};

/// The numbers go in the reply.
enum class TuneResult : uint8_t { ok, notReady, invalid, inactive, saveFailed };

/// Bits of the flags in replies and telemetry.
enum TuneFlag : uint8_t {
  tuneEnabled = 1 << 0,
  tuneImuReady = 1 << 1,
  tuneActive = 1 << 2,
  tunePulse = 1 << 3,
};

void bleBegin();
bool bleConnected();
uint32_t bleConnection(); ///< Changes with every connection and disconnection

/// Each gets the next command that came in. They return false if there is none.
bool bleReadMotion(Motion &motion);
bool bleReadTuneCommand(TuneCommand &command);
void bleClearMotion(); ///< Drops one that hasn't been read

/// Each sends a packet, if someone listens.
void bleNotifyStatus(bool fallen); ///< Only when it changes
void bleTuneReply(const TuneCommand &command, TuneResult result, uint8_t flags,
                  const balancio::control::PidGains &gains);
void bleTuneTelemetry(uint8_t flags, float leanError, float pwm, uint32_t sampleMs);
