#include "ble.h"
#include "config.h"

#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <freertos/queue.h>

namespace {
constexpr char kServiceUuid[] = "12345678-1234-1234-1234-1234567890ab";
constexpr char kNotifyUuid[] = "abcdefab-1234-5678-1234-abcdefabcdef";
constexpr char kWriteUuid[] = "fedcba98-7654-3210-7654-fedcba987654";
constexpr char kTuneUuid[] = "12345678-1234-1234-1234-1234567890ac";

BLECharacteristic *statusCharacteristic = nullptr;
BLECharacteristic *tuneCharacteristic = nullptr;
BLE2902 *statusSubscription = nullptr;
BLE2902 *tuneSubscription = nullptr;
QueueHandle_t motionQueue = nullptr;
QueueHandle_t tuneQueue = nullptr;
std::atomic<bool> connected{false};
std::atomic<uint32_t> connection{0};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    ++connection;
    connected = true;
  }

  void onDisconnect(BLEServer *server) override {
    connected = false;
    ++connection;
    xQueueReset(motionQueue);
    xQueueReset(tuneQueue);
    server->getAdvertising()->start();
  }
};

class MotionCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    const std::string value = characteristic->getValue();
    if (value.size() != 8) {
      return;
    }
    Target target;
    std::memcpy(&target.pitch, value.data(), 4);
    std::memcpy(&target.yaw, value.data() + 4, 4);
    if (std::isfinite(target.pitch) && std::isfinite(target.yaw)) {
      target.pitch += kUprightPitch;
      target.yaw = constrain(target.yaw, -510.0f, 510.0f);
      xQueueOverwrite(motionQueue, &target);
    }
  }
};

class TuneCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    const std::string value = characteristic->getValue();
    if (value.size() < 2 || value.size() != (value[0] == 'G' ? 14u : 2u)) {
      return;
    }
    TuneCommand command{value[0], static_cast<uint8_t>(value[1]), connection.load(), {}};
    if (command.opcode == 'G') {
      std::memcpy(&command.gains.kp, value.data() + 2, 4);
      std::memcpy(&command.gains.ki, value.data() + 6, 4);
      std::memcpy(&command.gains.kd, value.data() + 10, 4);
    }
    xQueueSend(tuneQueue, &command, 0);
  }
};

void notifyTune(uint8_t *packet, size_t size) {
  if (connected && tuneSubscription->getNotifications()) {
    tuneCharacteristic->setValue(packet, size);
    tuneCharacteristic->notify();
  }
}
} // namespace

void bleInit() {
  motionQueue = xQueueCreate(1, sizeof(Target));
  tuneQueue = xQueueCreate(8, sizeof(TuneCommand));
  if (!motionQueue || !tuneQueue) {
    Serial.println("Unable to allocate BLE command queues.");
    return;
  }

  BLEDevice::init("Balancio");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(kServiceUuid);

  statusCharacteristic = service->createCharacteristic(
      kNotifyUuid, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  statusSubscription = new BLE2902();
  statusCharacteristic->addDescriptor(statusSubscription);

  BLECharacteristic *motion = service->createCharacteristic(kWriteUuid, BLECharacteristic::PROPERTY_WRITE);
  motion->setCallbacks(new MotionCallbacks());

  tuneCharacteristic = service->createCharacteristic(
      kTuneUuid, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  tuneSubscription = new BLE2902();
  tuneCharacteristic->addDescriptor(tuneSubscription);
  tuneCharacteristic->setCallbacks(new TuneCallbacks());
  service->start();

  BLEAdvertising *advertising = server->getAdvertising();
  advertising->addServiceUUID(kServiceUuid);
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMinPreferred(0x12);
  advertising->start();
}

bool bleConnected() { return connected; }
uint32_t bleConnection() { return connection; }

bool bleReadTarget(Target &target) {
  return motionQueue && xQueueReceive(motionQueue, &target, 0) == pdTRUE;
}

void bleClearTarget() {
  if (motionQueue) {
    xQueueReset(motionQueue);
  }
}

bool bleReadTuneCommand(TuneCommand &command) {
  return tuneQueue && xQueueReceive(tuneQueue, &command, 0) == pdTRUE;
}

void bleNotifyStatus(bool fallen) {
  static bool lastFallen = false;
  static uint32_t lastConnection = 0;
  if (connected && statusSubscription->getNotifications() &&
      (lastFallen != fallen || lastConnection != connection)) {
    statusCharacteristic->setValue(fallen ? "F1" : "F0");
    statusCharacteristic->notify();
    lastFallen = fallen;
    lastConnection = connection;
  }
}

void bleTuneReply(const TuneCommand &command, TuneResult result, uint8_t flags,
                  const PitchGains &gains) {
  if (command.connection != connection) {
    return;
  }
  uint8_t packet[16] = {'A', command.id, static_cast<uint8_t>(result), flags};
  std::memcpy(packet + 4, &gains.kp, 4);
  std::memcpy(packet + 8, &gains.ki, 4);
  std::memcpy(packet + 12, &gains.kd, 4);
  notifyTune(packet, sizeof(packet));
}

void bleTuneTelemetry(uint8_t flags, float pitchError, float pwm, uint32_t sampleMs) {
  uint8_t packet[14] = {'T', flags};
  std::memcpy(packet + 2, &pitchError, 4);
  std::memcpy(packet + 6, &pwm, 4);
  std::memcpy(packet + 10, &sampleMs, 4);
  notifyTune(packet, sizeof(packet));
}
