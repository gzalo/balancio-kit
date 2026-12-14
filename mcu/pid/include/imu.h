#pragma once

#include <array>
#include "MPU6050_6Axis_MotionApps612.h"

struct ImuOffsets {
  std::array<int16_t, 3> accel;
  std::array<int16_t, 3> gyro;
};

class Imu {
public:
  Imu();
  ~Imu();

  bool setup(const ImuOffsets &offsets);
  bool startDmp(const ImuOffsets &offsets);
  bool calibrate(ImuOffsets &offsets);
  void measureGyro(float *ay, float *az, float *gx, float *gz);
  float measurePitch();
  float updatePitch(float currentAngle);
  float updateYaw(float currentYaw);
  bool getYPR(float &yaw, float &pitch, float &roll);

private:
  ImuOffsets readOffsets();
  void writeOffsets(const ImuOffsets &offsets);
  bool offsetsAreApplied(const ImuOffsets &expected);

  MPU6050 mpu_;
  ImuOffsets startupOffsets_{};
  float az_;
  float ay_;
  float gx_;
  float gy_;
  float gz_;
  float tau_ = 0.98; // Complementary filter coefficient

  float accelPitch_;
  float pitchDeg_;
  float pitchRad_;

  int16_t ax_b;
  int16_t ay_b;
  int16_t az_b;
  int16_t gx_b;
  int16_t gy_b;
  int16_t gz_b;
};
