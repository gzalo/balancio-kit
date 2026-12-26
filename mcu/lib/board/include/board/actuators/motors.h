#pragma once

#include <cstdint>

/// The two motors and their DRV8833 driver.
///
/// They are wired the other way round: what the board calls the left motor is the right wheel seen from
/// behind, and a positive PWM drives backward. drive() hides that. drivePwm() and the outputs don't.
class Motors {
public:
  /// What a motor gets, in the board's own sides and signs.
  struct Output {
    int pwm = 0;            ///< -255 to 255
    uint32_t reversals = 0; ///< Changes of direction since power-on
  };

  Motors();
  void begin();

  /// Lets the wheels turn freely until the next drive().
  void stop();

  /// Drives the motors, in the robot's own frame. They keep going until the next call or stop().
  /// @param left   PWM duty of the left wheel, from -1 (full backward) to 1 (full forward)
  /// @param right  Of the right one
  /// @param now    millis()
  void drive(float left, float right, uint32_t now);

  /// The same in PWM counts, -255 to 255, with the board's own sides and signs.
  void drivePwm(int leftPwm, int rightPwm, uint32_t now);

  /// Call it on a sample without a new command, so that a reversal assist fades on time.
  void refresh(uint32_t now);

  Output leftOutput() const { return left_.output; }
  Output rightOutput() const { return right_.output; }

  /// Goes to the next strength of the reversal assist: a short extra push when both motors change direction
  /// together, to cross the play of the gears. It is off at power-on.
  /// @return the new strength, in PWM counts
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
