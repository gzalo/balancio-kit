#pragma once

#include <array>
#include "MPU6050_6Axis_MotionApps612.h"

/// What to add to the raw readings, in the MPU6050's own axes and units. Each chip needs its own.
struct ImuOffsets {
  std::array<int16_t, 3> accel;
  std::array<int16_t, 3> gyro;
};
/// Of the first board. Board 2: accelerometer (1279, 1353, 1361), gyroscope (-35, 76, 28).
constexpr ImuOffsets kDefaultImuOffsets{{1284, 1305, 1462}, {-27, 62, -2}};

/// The MPU6050. Its motion processor (DMP) sends a packet every 10 ms with the angles it works out and the
/// raw readings behind them.
class Imu {
public:
  /// One packet in the robot's own frame: the lean is positive forward and turns are positive to the left.
  struct Reading {
    float leanRate;     ///< Gyro about the wheels' axle [rad/s]
    float turnRate;     ///< Gyro about the vertical axis [rad/s]
    float accelUp;      ///< Accelerometer along the body, 1 when the robot stands still upright [g]
    float accelForward; ///< Accelerometer across the body [g]
    float dmpLean;      ///< Lean from vertical, worked out by the DMP [rad]
  };

  /// The last packet as it comes, in the chip's axes.
  struct Raw {
    std::array<int16_t, 4> quaternion; ///< w, x, y, z; 16384 is 1
    std::array<int16_t, 3> gyro;       ///< 16.4 is 1 deg/s
    std::array<int16_t, 3> accel;      ///< 16384 is 1 g
  };

  /// Connects to the chip and starts the DMP.
  /// @return false if the chip doesn't answer
  bool begin(const ImuOffsets &offsets);

  /// Gets the newest packet.
  /// @return false, with reading unchanged, if there is none since the last call or the DMP isn't running
  bool read(Reading &reading);
  bool ready() const { return ready_; }   ///< The DMP is running
  const Raw &raw() const { return raw_; } ///< Of the last read()

  /// Restarts the DMP, after startRaw() or with other offsets.
  bool startDmp(const ImuOffsets &offsets);

  /// Measures the offsets with the operator's help over serial. Stops the DMP: call startDmp() afterwards.
  /// @return false, with offsets unchanged or unusable, if it failed or was canceled
  bool calibrate(ImuOffsets &offsets);

  /// Switches to the bare accelerometer at 1 kHz, for readRawAccel(). read() stops working until startDmp().
  void startRaw();
  void readRawAccel(int16_t *xyz) { mpu_.getAcceleration(&xyz[0], &xyz[1], &xyz[2]); }

private:
  ImuOffsets readOffsets();
  void writeOffsets(const ImuOffsets &offsets);
  bool offsetsAreApplied(const ImuOffsets &expected);

  MPU6050 mpu_;
  ImuOffsets startupOffsets_{};
  Raw raw_{};
  bool ready_ = false;
};
