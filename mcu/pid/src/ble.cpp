#include <Arduino.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "target.h"
#include "ble.h"

#define SERVICE_UUID          "12345678-1234-1234-1234-1234567890ab"
#define CHAR_NOTIFY_UUID      "abcdefab-1234-5678-1234-abcdefabcdef"
#define CHAR_WRITE_UUID       "fedcba98-7654-3210-7654-fedcba987654"

BLEServer* pServer = nullptr;
BLECharacteristic* pNotifyChar = nullptr;

bool deviceConnected = false;
bool lastSentStatus = false;
uint32_t counter = 0;

float desiredP = 800;
float desiredI = 10000;
float desiredD = 30;

float desiredPitch = 0; // radians
float desiredYaw = 0; // radians

// Callback for connection state
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    pServer->getAdvertising()->start(); // Resume advertising
  }
};

class MyWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) {
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue.length() == 12) {
        memcpy(&desiredP, rxValue.data(), 4);
        memcpy(&desiredI, rxValue.data() + 4, 4);
        memcpy(&desiredD, rxValue.data() + 8, 4);
    } else if (rxValue.length() == 8) {
        memcpy(&desiredPitch, rxValue.data(), 4);
        memcpy(&desiredYaw, rxValue.data() + 4, 4);
    }
  }
};

void bleInit(){
  BLEDevice::init("Balancio"); 

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  // Notify characteristic (ESP32 → PC)
  pNotifyChar = pService->createCharacteristic(
                  CHAR_NOTIFY_UUID,
                  BLECharacteristic::PROPERTY_READ |
                  BLECharacteristic::PROPERTY_NOTIFY
                );
  pNotifyChar->addDescriptor(new BLE2902());

  // Write characteristic (PC → ESP32)
  BLECharacteristic *pWriteChar = pService->createCharacteristic(
                  CHAR_WRITE_UUID,
                  BLECharacteristic::PROPERTY_WRITE
                );
  pWriteChar->setCallbacks(new MyWriteCallbacks());

  pService->start();

  // Start advertising
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
}

void bleNotifyStatus(bool fallen){
    if(deviceConnected && fallen != lastSentStatus){ 
        char buffer[20];
        sprintf(buffer, "F%d", fallen ? 1 : 0);
        pNotifyChar->setValue(buffer);
        pNotifyChar->notify(); // Send data to PC
        lastSentStatus = fallen;
    }
}

void bleSendParams(float currentPitch, float motorValue){
    if(deviceConnected){ 
        uint8_t buffer[8];
        memcpy(buffer, &currentPitch, sizeof(currentPitch));
        memcpy(buffer + sizeof(currentPitch), &motorValue, sizeof(motorValue));
        pNotifyChar->setValue(buffer, 8);
        pNotifyChar->notify(); // Send data to PC
    }
}

void bleUpdateTarget(Target *target) {
  target->pitch = desiredPitch + 1.5707; // offset -> positive => backwards
  target->yaw = desiredYaw;
}

//void bleUpdateTarget(float *p, float *i, float *d) {
    //target->pitch = desiredPitch - 0.04; // offset -> positive => backwards
    //*desiredMotorOffset = desiredPitch;
    //target->yaw = desiredYaw;
    /* *p = desiredP;
    *i = desiredI;
    *d = desiredD;
}

*/