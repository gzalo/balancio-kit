#include <board/storage/run_log.h>

#include <Arduino.h>

void RunLog::begin() {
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

void RunLog::add(const Sample &sample) {
  if (ready() && count_ < kMaxSamples) buffer_[count_++] = sample;
}

void RunLog::save(float travelled, float heading) {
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

void RunLog::dump() {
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

bool RunLog::read(uint32_t slot, Header &header) const {
  return esp_partition_read(flash_, slot * kSlotBytes, &header, sizeof(header)) == ESP_OK &&
         header.magic == kMagic && header.count <= kMaxSamples;
}
