#pragma once

#include <cstdint>

/// Turns the readings of a button into events, without its bounces.
///
/// A press gives kPressed when it goes down and kReleased when it comes up, with kHeld in between if it
/// lasts a second. It doesn't read the pin itself, so it can be tested on a computer.
class Button {
public:
  enum class Event { kNone, kPressed, kHeld, kReleased };

  /// Call it on every loop.
  /// @param down  The reading
  /// @param now   millis()
  Event update(bool down, uint32_t now) {
    if (down != last_) {
      last_ = down;
      changedAt_ = now;
    }
    if (down != stable_ && now - changedAt_ >= kDebounceMs) {
      stable_ = down;
      if (down) held_ = false;
      return down ? Event::kPressed : Event::kReleased;
    }
    if (stable_ && down && !held_ && now - changedAt_ >= kHoldMs) {
      held_ = true;
      return Event::kHeld;
    }
    return Event::kNone;
  }

  /// Starts again from this reading, without an event. Call it after something that blocked the loop: what
  /// the button did meanwhile shouldn't count.
  void reset(bool down, uint32_t now) {
    stable_ = last_ = down;
    changedAt_ = now;
    held_ = down; // A press from before doesn't become a hold.
  }

private:
  static constexpr uint32_t kDebounceMs = 40, kHoldMs = 1000;
  bool stable_ = false, last_ = false, held_ = false;
  uint32_t changedAt_ = 0;
};
