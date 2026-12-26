#pragma once

#include <cstddef>
#include <cstdint>
#include <esp_partition.h>

/// Records runs, so that they can be studied later without a cable during the run.
///
/// start(), then add() on every sample, then save() once the motors are off. tools/read_runs.py reads the
/// saved runs. Each takes one slot of the unused "spiffs" partition of the flash; when all are taken it
/// stops recording. Runs longer than 65 s keep the first 65.
class RunLog {
public:
  /// As the board measures it, in its own sides and signs. The format is fixed: runs already saved use it.
  struct Sample {
    int16_t gyro[2];  ///< About the axle and the vertical axis; 16.4 is 1 deg/s
    int16_t accel[2]; ///< Up and forward; 16384 is 1 g
    int16_t pwm[2];   ///< Of the board's left and right motor
  };

  void begin();

  /// Whether there is room for another run.
  bool ready() const { return buffer_ != nullptr && next_ < slots_; }

  void start() {
    count_ = 0;
    driveAt_ = -1;
  }
  void add(const Sample &sample);

  /// Notes that the robot starts to drive now.
  void markDrive() { driveAt_ = count_; }

  /// Writes the run to the flash, with the distance [m] and heading [rad] that were estimated. Takes a second
  /// or two, and nothing else runs meanwhile. Skips runs shorter than a second.
  void save(float travelled, float heading);

  /// Sends all the saved runs over serial.
  void dump();

private:
  struct Header {
    uint32_t magic;
    uint32_t count;
    int32_t driveAt;
    float travelled;
    float heading;
  };
  static constexpr uint32_t kMagic = 0x314E5552; // "RUN1"
  static constexpr size_t kSlotBytes = 80 * 1024;
  static constexpr uint32_t kMaxSamples = 6500; // 65 s

  bool read(uint32_t slot, Header &header) const;
  static_assert(sizeof(Header) + kMaxSamples * sizeof(Sample) <= kSlotBytes, "A run must fit in a slot");

  const esp_partition_t *flash_ = nullptr;
  Sample *buffer_ = nullptr;
  uint32_t slots_ = 0, next_ = 0, count_ = 0;
  int32_t driveAt_ = -1;
};
