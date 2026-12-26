#pragma once

#include <Preferences.h>

/// Values that survive a power-off, in the ESP32's flash. T can be any plain struct.
///
/// @code
///   PidGains gains = kDefaults;
///   settings.load("pitch-pid", gains);   // Keeps the defaults if nothing was saved
/// @endcode
class Settings {
public:
  void begin() { ready_ = preferences_.begin("balancio", false); }

  /// @param key  At most 15 characters
  /// @return false, with value unchanged, if nothing of this size was saved
  template <typename T> bool load(const char *key, T &value) {
    T saved;
    if (!ready_ || preferences_.getBytesLength(key) != sizeof(T) ||
        preferences_.getBytes(key, &saved, sizeof(T)) != sizeof(T)) {
      return false;
    }
    value = saved;
    return true;
  }

  /// Only with the motors off: writing to the flash stops everything for a moment.
  template <typename T> bool save(const char *key, const T &value) {
    return ready_ && preferences_.putBytes(key, &value, sizeof(T)) == sizeof(T);
  }

private:
  Preferences preferences_;
  bool ready_ = false;
};
