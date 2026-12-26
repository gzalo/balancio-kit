#pragma once

#include <Arduino.h>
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

  void init() {
    flash_ = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
    buffer_ = static_cast<Sample *>(malloc(kMaxSamples * sizeof(Sample)));
    if (flash_ == nullptr || buffer_ == nullptr) {
      Serial.println("Run log unavailable.");
      return;
    }
    slots_ = flash_->size / kSlotBytes;
    Header header;
    while (next_ < slots_ && read(next_, header)) ++next_;
    Serial.printf("Run log: %u of %u slots used.\n", next_, slots_);
  }

  bool ready() const { return buffer_ != nullptr && next_ < slots_; }

  void start() {
    count_ = 0;
    driveAt_ = -1;
  }
  void markDrive() { driveAt_ = count_; }
  void add(const Sample &sample) {
    if (ready() && count_ < kMaxSamples) buffer_[count_++] = sample;
  }

  // Blocks for a second or two: call it with the motors off.
  void save(float travelled, float heading) {
    if (!ready() || count_ < 100) return;
    const Header header{kMagic, count_, driveAt_, travelled, heading};
    const size_t offset = next_ * kSlotBytes;
    // The header goes last, so an interrupted save isn't taken for a run.
    const bool saved =
        esp_partition_erase_range(flash_, offset, kSlotBytes) == ESP_OK &&
        esp_partition_write(flash_, offset + sizeof(header), buffer_, count_ * sizeof(Sample)) == ESP_OK &&
        esp_partition_write(flash_, offset, &header, sizeof(header)) == ESP_OK;
    Serial.printf(saved ? "Run %u saved.\n" : "Run %u could not be saved.\n", next_);
    if (saved) ++next_;
  }

  void dump() {
    for (uint32_t slot = 0; slot < next_; ++slot) {
      Header header;
      if (!read(slot, header)) continue;
      const size_t bytes = header.count * sizeof(Sample);
      Serial.printf("LOG run=%u drive=%d travelled=%.4f heading=%.4f bytes=%u\n", slot, header.driveAt,
                    header.travelled, header.heading, bytes);
      uint8_t block[256];
      for (size_t at = 0; at < bytes; at += sizeof(block)) {
        const size_t n = min(sizeof(block), bytes - at);
        esp_partition_read(flash_, slot * kSlotBytes + sizeof(header) + at, block, n);
        Serial.write(block, n);
      }
      Serial.println();
    }
    Serial.println("LOG end");
  }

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

  bool read(uint32_t slot, Header &header) const {
    return esp_partition_read(flash_, slot * kSlotBytes, &header, sizeof(header)) == ESP_OK &&
           header.magic == kMagic && header.count <= kMaxSamples;
  }
  static_assert(sizeof(Header) + kMaxSamples * sizeof(Sample) <= kSlotBytes, "A run must fit in a slot");

  const esp_partition_t *flash_ = nullptr;
  Sample *buffer_ = nullptr;
  uint32_t slots_ = 0, next_ = 0, count_ = 0;
  int32_t driveAt_ = -1;
};
