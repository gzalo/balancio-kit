#include <board/sensors/imu.h>
#include <board/pins.h>

namespace {
constexpr float kUpright = 1.5707f; // DMP roll of the standing robot [rad]
}

bool Imu::begin(const ImuOffsets &offsets) {
  Wire.begin(pins::kSda, pins::kScl, 400000);
  if (!mpu_.testConnection()) {
    Serial.println(F("MPU6050 connection failed."));
    return false;
  }
  mpu_.initialize();
  startupOffsets_ = readOffsets();
  return startDmp(offsets);
}

bool Imu::startDmp(const ImuOffsets &offsets) {
  ready_ = false;
  const uint8_t status = mpu_.dmpInitialize();
  if (status != 0) {
    Serial.printf("MPU6050 DMP initialization failed (%u).\n", status);
    return false;
  }
  writeOffsets(offsets);
  if (!offsetsAreApplied(offsets)) {
    Serial.println(F("MPU6050 offset register readback failed."));
    return false;
  }
  mpu_.setDMPEnabled(true);
  ready_ = true;
  return true;
}

void Imu::startRaw() {
  ready_ = false;
  mpu_.setDMPEnabled(false);
  mpu_.setDLPFMode(MPU6050_DLPF_BW_256); // Accelerometer: 260 Hz bandwidth, 1 kHz rate
}

ImuOffsets Imu::readOffsets() {
  return {{mpu_.getXAccelOffset(), mpu_.getYAccelOffset(), mpu_.getZAccelOffset()},
          {mpu_.getXGyroOffset(), mpu_.getYGyroOffset(), mpu_.getZGyroOffset()}};
}

void Imu::writeOffsets(const ImuOffsets &offsets) {
  mpu_.setXAccelOffset(offsets.accel[0]);
  mpu_.setYAccelOffset(offsets.accel[1]);
  mpu_.setZAccelOffset(offsets.accel[2]);
  mpu_.setXGyroOffset(offsets.gyro[0]);
  mpu_.setYGyroOffset(offsets.gyro[1]);
  mpu_.setZGyroOffset(offsets.gyro[2]);
}

bool Imu::offsetsAreApplied(const ImuOffsets &expected) {
  const ImuOffsets actual = readOffsets();
  return actual.accel == expected.accel && actual.gyro == expected.gyro;
}

bool Imu::read(balancio::ImuSample &sample) {
  uint8_t packet[64];
  if (!ready_ || !mpu_.dmpGetCurrentFIFOPacket(packet)) {
    return false;
  }
  Quaternion q;
  VectorFloat gravity;
  float ypr[3];
  mpu_.dmpGetQuaternion(raw_.quaternion.data(), packet);
  mpu_.dmpGetGyro(raw_.gyro.data(), packet);
  mpu_.dmpGetAccel(raw_.accel.data(), packet);
  mpu_.dmpGetQuaternion(&q, packet);
  mpu_.dmpGetGravity(&gravity, &q);
  mpu_.dmpGetYawPitchRoll(ypr, &q, &gravity);
  if (!isfinite(ypr[0]) || !isfinite(ypr[1]) || !isfinite(ypr[2])) {
    return false;
  }
  // The chip lies on its side: x is the axle, y points up and z forward.
  sample.leanRate = raw_.gyro[0] / 16.4f * DEG_TO_RAD;
  sample.turnRate = raw_.gyro[1] / 16.4f * DEG_TO_RAD;
  sample.accelUp = raw_.accel[1] / 16384.0f;
  sample.accelForward = raw_.accel[2] / 16384.0f;
  sample.dmpLean = ypr[2] - kUpright;
  return true;
}
