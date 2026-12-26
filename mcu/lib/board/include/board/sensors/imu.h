#pragma once

#include <array>
#include <balancio/types.h>
#include "MPU6050_6Axis_MotionApps612.h"

struct ImuOffsets {
  std::array<int16_t, 3> accel;
  std::array<int16_t, 3> gyro;
};
// Of the first board. Board 2: accelerometer (1279, 1353, 1361), gyroscope (-35, 76, 28).
constexpr ImuOffsets kDefaultImuOffsets{{1284, 1305, 1462}, {-27, 62, -2}};

class Imu {
public:
  // The DMP packet as it comes, in the chip's axes: quaternion (w, x, y, z) / 16384, gyro at +-2000 deg/s,
  // accel at +-2 g.
  struct Raw {
    std::array<int16_t, 4> quaternion;
    std::array<int16_t, 3> gyro;
    std::array<int16_t, 3> accel;
  };

  bool setup(const ImuOffsets &offsets);
  bool startDmp(const ImuOffsets &offsets);
  bool calibrate(ImuOffsets &offsets);
  // False if there is no new sample.
  bool read(balancio::ImuSample &sample);
  const Raw &raw() const { return raw_; } // Of the last read()

  void startRaw(); // Accelerometer only, at 1 kHz. Call startDmp() afterwards.
  void readRawAccel(int16_t *xyz) { mpu_.getAcceleration(&xyz[0], &xyz[1], &xyz[2]); }

private:
  ImuOffsets readOffsets();
  void writeOffsets(const ImuOffsets &offsets);
  bool offsetsAreApplied(const ImuOffsets &expected);

  MPU6050 mpu_;
  ImuOffsets startupOffsets_{};
  Raw raw_{};
};
