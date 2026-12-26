#pragma once

#include <Preferences.h>

// Settings kept in the ESP32's flash. Write only with the motors off.
class Settings {
public:
  void begin() { ready_ = preferences_.begin("balancio", false); }

  // False, and value unchanged, if there is none of this size.
  template <typename T> bool load(const char *key, T &value) {
    T saved;
    if (!ready_ || preferences_.getBytesLength(key) != sizeof(T) ||
        preferences_.getBytes(key, &saved, sizeof(T)) != sizeof(T)) {
      return false;
    }
    value = saved;
    return true;
  }

  template <typename T> bool save(const char *key, const T &value) {
    return ready_ && preferences_.putBytes(key, &value, sizeof(T)) == sizeof(T);
  }

private:
  Preferences preferences_;
  bool ready_ = false;
};
