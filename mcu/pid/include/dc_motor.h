#pragma once

#include <cstdint>

class Motors {
public:
  struct Output {
    int pwm = 0;
    uint32_t reversals = 0;
  };

  Motors();
  void init();
  void stop();
  void drive(int leftPwm, int rightPwm, uint32_t now, bool assistAllowed);
  void refresh(uint32_t now);

  Output leftOutput() const { return left_.output; }
  Output rightOutput() const { return right_.output; }
  int cycleReversalAssist();

private:
  struct Wheel {
    Wheel(uint8_t forward, uint8_t reverse, uint8_t forwardPwm, uint8_t reversePwm)
        : forwardPin(forward), reversePin(reverse), forwardChannel(forwardPwm),
          reverseChannel(reversePwm) {}

    const uint8_t forwardPin;
    const uint8_t reversePin;
    const uint8_t forwardChannel;
    const uint8_t reverseChannel;
    Output output{};
    int requested = 0;
    int direction = 0;
    int pendingDirection = 0;
    int assistDirection = 0;
    uint32_t directionSince = 0;
    uint32_t lastAssist = 0;

    void init();
    void stop();
    void command(int pwm, uint32_t now, int assist);
    void refresh(uint32_t now, int assist);
    void apply(int pwm);
  };

  Wheel left_;
  Wheel right_;
  int reversalAssist_ = 0;
};
