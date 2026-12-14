#pragma once

#include <cstdint>
#include "target.h"

struct PitchGains {
  float kp;
  float ki;
  float kd;
};

struct TuneCommand {
  char opcode;
  uint8_t id;
  uint32_t connection;
  PitchGains gains;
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
bool bleReadTarget(Target &target);
void bleClearTarget();
bool bleReadTuneCommand(TuneCommand &command);
void bleNotifyStatus(bool fallen);
void bleTuneReply(const TuneCommand &command, TuneResult result, uint8_t flags,
                  const PitchGains &gains);
void bleTuneTelemetry(uint8_t flags, float pitchError, float pwm, uint32_t sampleMs);
