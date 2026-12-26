// The BLE service, as bytes in and out. remote.h decides what they do.
#pragma once

#include <balancio/controllers/pid.h>
#include <cstdint>

using Motion = balancio::PidController::Command;

struct TuneCommand {
  char opcode;
  uint8_t id;
  uint32_t connection;
  balancio::PidGains gains;
};

enum class TuneResult : uint8_t { ok, notReady, invalid, inactive, saveFailed };

enum TuneFlag : uint8_t {
  tuneEnabled = 1 << 0,
  tuneImuReady = 1 << 1,
  tuneActive = 1 << 2,
  tunePulse = 1 << 3,
};

void bleInit();
bool bleConnected();
uint32_t bleConnection();
bool bleReadMotion(Motion &motion);
void bleClearMotion();
bool bleReadTuneCommand(TuneCommand &command);
void bleNotifyStatus(bool fallen);
void bleTuneReply(const TuneCommand &command, TuneResult result, uint8_t flags,
                  const balancio::PidGains &gains);
void bleTuneTelemetry(uint8_t flags, float leanError, float pwm, uint32_t sampleMs);
