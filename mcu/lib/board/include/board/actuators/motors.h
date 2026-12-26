#pragma once

#include <balancio/types.h>
#include <cstdint>

// The motors are wired the other way round: the left motor here is the right wheel seen from behind, and
// positive PWM drives backward. Only drive() uses the robot's own sides and signs.
class Motors {
public:
  struct Output {
    int pwm = 0;
    uint32_t reversals = 0;
  };

  Motors();
  void init();
  void stop();
  // Assists reversals if both duties are the same: not while turning.
  void drive(const balancio::WheelDuty &duty, uint32_t now);
  void drivePwm(int leftPwm, int rightPwm, uint32_t now);
  void refresh(uint32_t now); // Without a new duty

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
