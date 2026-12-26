#pragma once

#include <cstdint>

// Debounces the button and tells a hold from a press. It has no hardware of its own: give it the reading.
class Button {
public:
  enum class Event { kNone, kPressed, kHeld, kReleased };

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

  // After blocking: whatever happened meanwhile isn't an event.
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
