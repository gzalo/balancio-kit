#include "imu.h"
#include "config.h"

Imu::Imu() {}

Imu::~Imu() {}

bool Imu::setup(const ImuOffsets &offsets) {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  if (!mpu_.testConnection()) {
    Serial.println(F("MPU6050 connection failed."));
    return false;
  }
  mpu_.initialize();
  startupOffsets_ = readOffsets();
  return startDmp(offsets);
}

bool Imu::startDmp(const ImuOffsets &offsets) {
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
  return true;
}

void Imu::startRaw() {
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

bool Imu::getYPR(float &yaw, float &pitch, float &roll) {
  // Polling: get latest packet from FIFO
  uint8_t fifoBuffer[64];
  if (mpu_.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    Quaternion q;
    VectorFloat gravity;
    float ypr[3];
    mpu_.dmpGetQuaternion(rawQuat_.data(), fifoBuffer);
    mpu_.dmpGetGyro(rawGyro_.data(), fifoBuffer);
    mpu_.dmpGetAccel(rawAccel_.data(), fifoBuffer);
    mpu_.dmpGetQuaternion(&q, fifoBuffer);
    mpu_.dmpGetGravity(&gravity, &q);
    mpu_.dmpGetYawPitchRoll(ypr, &q, &gravity);
    if (!isfinite(ypr[0]) || !isfinite(ypr[1]) || !isfinite(ypr[2])) {
      return false;
    }

    yaw   = ypr[0];  // radians
    pitch = ypr[1];  // radians
    roll  = ypr[2];  // radians
    return true;
  }
  return false;
}

void Imu::measureGyro(float *ay, float *az, float *gx, float *gz) {
// gyro (+/- 250 deg/s) accel (+/- 2g)
#ifdef BALANCIO_BOARD
  // Rotate coordinates (swap y and z, invert y) to compensate for rotated
  // MPU6050
  mpu_.getMotion6(&ax_b, &az_b, &ay_b, &gx_b, &gz_b, &gy_b);
  ay_b *= -1.0;
  gy_b *= -1.0;
#else
  mpu.getMotion6(&ax_b, &ay_b, &az_b, &gx_b, &gy_b, &gz_b);
#endif

  ay_ = 4 * (ay_b / 65535.0);         // g
  az_ = 4 * (az_b / 65535.0);         // g
  gx_ = 2 * 250 * (gx_b / (65535.0)); // deg/s
  gz_ = 2 * 250 * (gz_b / (65535.0)); // deg/s

  *ay = ay_;
  *az = az_;
  *gx = gx_;
  *gz = gz_;
}

float Imu::measurePitch() {
  measureGyro(&ay_, &az_, &gx_, &gz_);
  return atan2(ay_, az_);
}

float Imu::updatePitch(float currentAngle) {
  float currentAngleDeg = -currentAngle * RAD_TO_DEG;

  measureGyro(&ay_, &az_, &gx_, &gz_);
  accelPitch_ = measurePitch() * RAD_TO_DEG;

  // Complementary filter between acceleration and gyroscopic pitch estimation.
  pitchDeg_ = (tau_) * (currentAngleDeg + gx_ * LOOP_PERIOD) +
              (1 - tau_) * (accelPitch_);
  pitchRad_ = -pitchDeg_ * DEG_TO_RAD;

  return pitchRad_;
}

float Imu::updateYaw(float currentYaw) {
  measureGyro(&ay_, &az_, &gx_, &gz_);

  // Integrate angular velocity to estimate the yaw angle
  return currentYaw + gz_ * DEG_TO_RAD;
}
