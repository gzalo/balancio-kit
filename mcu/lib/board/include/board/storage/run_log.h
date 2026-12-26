#pragma once

#include <cstddef>
#include <cstdint>
#include <esp_partition.h>

// Records balancing runs without a cable: samples go to RAM, then to the unused "spiffs" flash
// partition once the motors are off. Each run takes one slot; a full log stops recording.
class RunLog {
public:
  struct Sample {
    int16_t gyro[2];  // axle, vertical; +-2000 deg/s
    int16_t accel[2]; // up, forward; +-2 g
    int16_t pwm[2];   // firmware left, right
  };

  void init();
  bool ready() const { return buffer_ != nullptr && next_ < slots_; }

  void start() {
    count_ = 0;
    driveAt_ = -1;
  }
  void markDrive() { driveAt_ = count_; }
  void add(const Sample &sample);

  // Blocks for a second or two: call it with the motors off.
  void save(float travelled, float heading);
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
