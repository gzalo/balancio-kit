#include <Arduino.h>
#include <array>
#include <cmath>
#include <utility>

#include "I2Cdev.h"
#include "imu.h"

namespace {
constexpr uint8_t kAddress = MPU6050_DEFAULT_ADDRESS;
constexpr size_t kAxes = 3;
constexpr size_t kPoseCount = 12;
constexpr uint8_t kMotionDataBytes = 14;
constexpr int kSampleCount = 200;
constexpr int kSampleIntervalMs = 5;
constexpr double kAccelCountsPerG = 16384.0; // ±2 g range
constexpr double kGyroCountsPerDps = 131.0;  // ±250 degrees/s range
constexpr double kMinPoseDistanceG = 0.25;
constexpr double kMaxFitErrorG = 0.035;

using Vector = std::array<double, kAxes>;
using Poses = std::array<Vector, kPoseCount>;
using MotionReading = std::array<int16_t, 2 * kAxes>;

struct Sample {
  Vector accel; // g
  Vector gyro;  // raw counts
};

enum class SampleStatus { ready, movement, readError };

double squaredDistance(const Vector &a, const Vector &b) {
  double sum = 0.0;
  for (size_t axis = 0; axis < kAxes; ++axis) {
    const double delta = a[axis] - b[axis];
    sum += delta * delta;
  }
  return sum;
}

bool readMotion(MotionReading &reading) {
  uint8_t data[kMotionDataBytes];
  if (I2Cdev::readBytes(kAddress, MPU6050_RA_ACCEL_XOUT_H, kMotionDataBytes, data) !=
      kMotionDataBytes) {
    return false;
  }

  // The burst contains three accel words, temperature, then three gyro words.
  for (size_t channel = 0; channel < reading.size(); ++channel) {
    const size_t byte = 2 * (channel + (channel >= kAxes));
    reading[channel] = static_cast<int16_t>((data[byte] << 8) | data[byte + 1]);
  }
  return true;
}

SampleStatus measurePose(Sample &sample) {
  std::array<int32_t, 2 * kAxes> sum{};
  MotionReading low{}, high{};

  delay(300); // Let the board and the sensor's filters settle after the prompt.
  for (int n = 0; n < kSampleCount; ++n) {
    MotionReading reading;
    if (!readMotion(reading)) {
      return SampleStatus::readError;
    }

    for (size_t channel = 0; channel < reading.size(); ++channel) {
      const int16_t value = reading[channel];
      sum[channel] += value;
      if (n == 0 || value < low[channel]) {
        low[channel] = value;
      }
      if (n == 0 || value > high[channel]) {
        high[channel] = value;
      }
    }
    delay(kSampleIntervalMs);
  }

  for (size_t axis = 0; axis < kAxes; ++axis) {
    if (high[axis] - low[axis] > 0.05 * kAccelCountsPerG ||
        high[axis + kAxes] - low[axis + kAxes] > 3.0 * kGyroCountsPerDps) {
      return SampleStatus::movement;
    }
    sample.accel[axis] = sum[axis] / (kSampleCount * kAccelCountsPerG);
    sample.gyro[axis] = static_cast<double>(sum[axis + kAxes]) / kSampleCount;
  }
  return SampleStatus::ready;
}

bool waitForEnter() {
  while (Serial.available()) {
    Serial.read();
  }
  for (;;) {
    const int key = Serial.read();
    if (key == '\r' || key == '\n') {
      return true;
    }
    if (key == 'q' || key == 'Q' || key == 27) {
      return false;
    }
    delay(10);
  }
}

bool capturePose(const Poses &poses, size_t accepted, Sample &sample) {
  for (;;) {
    Serial.println("Rest the board in this orientation and press Enter.");
    if (!waitForEnter()) {
      Serial.println("IMU calibration canceled.");
      return false;
    }
    Serial.println("Sampling. Keep the board still.");
    const SampleStatus status = measurePose(sample);
    if (status == SampleStatus::readError) {
      Serial.println("MPU6050 read failed. Check the wiring.");
      return false;
    }
    if (status == SampleStatus::movement) {
      Serial.println("Motion detected. Wait for the board to settle and retry.");
      continue;
    }

    const double gravitySquared = squaredDistance(sample.accel, {});
    if (gravitySquared < 0.75 * 0.75 || gravitySquared > 1.25 * 1.25) {
      Serial.println("Acceleration is far from 1 g. Check the sensor.");
      return false;
    }
    bool distinct = true;
    for (size_t i = 0; i < accepted; ++i) {
      if (squaredDistance(poses[i], sample.accel) < kMinPoseDistanceG * kMinPoseDistanceG) {
        distinct = false;
        break;
      }
    }
    if (distinct) {
      return true;
    }
    Serial.println("Pose too similar to an earlier one. Tilt or flip the board.");
  }
}

bool fitSphere(const Poses &poses, Vector &bias, double &radius, double &rmsError) {
  Vector mean{};
  for (const Vector &pose : poses) {
    for (size_t axis = 0; axis < kAxes; ++axis) {
      mean[axis] += pose[axis] / poses.size();
    }
  }

  // For centered poses q, solve mean(q*q^T) * (bias - mean) = mean(q*|q|²)/2.
  std::array<std::array<double, kAxes + 1>, kAxes> system{};
  for (const Vector &pose : poses) {
    const double radiusSquared = squaredDistance(pose, mean);
    for (size_t row = 0; row < kAxes; ++row) {
      const double centered = (pose[row] - mean[row]) / poses.size();
      for (size_t col = 0; col < kAxes; ++col) {
        system[row][col] += centered * (pose[col] - mean[col]);
      }
      system[row][kAxes] += 0.5 * centered * radiusSquared;
    }
  }

  for (size_t col = 0; col < kAxes; ++col) {
    size_t pivot = col;
    for (size_t row = col + 1; row < kAxes; ++row) {
      if (std::abs(system[row][col]) > std::abs(system[pivot][col])) {
        pivot = row;
      }
    }
    // An almost planar set of poses cannot constrain the center in all axes.
    if (std::abs(system[pivot][col]) < 0.04) {
      return false;
    }
    std::swap(system[col], system[pivot]);
    const double divisor = system[col][col];
    for (size_t j = col; j <= kAxes; ++j) {
      system[col][j] /= divisor;
    }
    for (size_t row = 0; row < kAxes; ++row) {
      if (row == col) {
        continue;
      }
      const double factor = system[row][col];
      for (size_t j = col; j <= kAxes; ++j) {
        system[row][j] -= factor * system[col][j];
      }
    }
  }

  for (size_t axis = 0; axis < kAxes; ++axis) {
    bias[axis] = mean[axis] + system[axis][kAxes];
  }
  radius = 0.0;
  std::array<double, kPoseCount> distances;
  for (size_t i = 0; i < poses.size(); ++i) {
    distances[i] = std::sqrt(squaredDistance(poses[i], bias));
    radius += distances[i] / poses.size();
  }
  double sumSquaredError = 0.0;
  for (double distance : distances) {
    const double error = distance - radius;
    sumSquaredError += error * error;
  }
  rmsError = std::sqrt(sumSquaredError / poses.size());
  return std::abs(radius - 1.0) <= 0.10 && rmsError <= kMaxFitErrorG;
}

bool computeOffsets(const ImuOffsets &initial, const Vector &accelBias,
                    const Vector &gyroBias, ImuOffsets &offsets) {
  for (size_t axis = 0; axis < kAxes; ++axis) {
    // One register unit shifts the output by 8 accel or 4 gyro counts.
    // An even accel delta preserves the register's temperature-compensation bit.
    const double accelBiasCounts = accelBias[axis] * kAccelCountsPerG;
    const long accel = initial.accel[axis] + 2 * std::lround(-accelBiasCounts / 16.0);
    const long gyro = initial.gyro[axis] + std::lround(-gyroBias[axis] / 4.0);
    if (accel < INT16_MIN || accel > INT16_MAX || gyro < INT16_MIN || gyro > INT16_MAX) {
      return false;
    }
    offsets.accel[axis] = static_cast<int16_t>(accel);
    offsets.gyro[axis] = static_cast<int16_t>(gyro);
  }
  return true;
}

bool verifyPose(const Vector &accelBias, const Sample &before) {
  Sample after;
  if (measurePose(after) != SampleStatus::ready) {
    Serial.println("Verification sample failed. Keep the board still and check the wiring.");
    return false;
  }

  Vector expected;
  for (size_t axis = 0; axis < kAxes; ++axis) {
    expected[axis] = before.accel[axis] - accelBias[axis];
  }
  const double gravity = std::sqrt(squaredDistance(after.accel, {}));
  const double gyroSpeed = std::sqrt(squaredDistance(after.gyro, {})) / kGyroCountsPerDps;
  Serial.printf("Verification: %.4f g, gyro %.3f degrees/s\n", gravity, gyroSpeed);
  return std::abs(gravity - 1.0) <= 0.06 && gyroSpeed <= 1.0 &&
         squaredDistance(after.accel, expected) <= 0.04 * 0.04;
}
} // namespace

bool Imu::calibrate(ImuOffsets &offsets) {
  mpu_.setDMPEnabled(false);
  mpu_.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu_.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  writeOffsets(startupOffsets_);
  if (!offsetsAreApplied(startupOffsets_)) {
    Serial.println("MPU6050 offset register readback failed.");
    return false;
  }

  Serial.println("Use different sides and tilted poses. Send Q between poses to cancel.");
  Poses poses;
  Vector gyroBias{};
  for (size_t i = 0; i < poses.size(); ++i) {
    Serial.printf("Pose %u of %u\n", static_cast<unsigned>(i + 1),
                  static_cast<unsigned>(poses.size()));
    Sample sample;
    if (!capturePose(poses, i, sample)) {
      return false;
    }
    poses[i] = sample.accel;
    for (size_t axis = 0; axis < kAxes; ++axis) {
      gyroBias[axis] += sample.gyro[axis] / poses.size();
    }
    Serial.println("Pose accepted.");
  }

  Vector accelBias;
  double radius, rmsError;
  if (!fitSphere(poses, accelBias, radius, rmsError)) {
    Serial.println("Sphere fit failed. Use poses spread across all three axes.");
    return false;
  }
  Serial.printf("Sphere radius: %.4f g, RMS error: %.4f g\n", radius, rmsError);

  if (!computeOffsets(startupOffsets_, accelBias, gyroBias, offsets)) {
    Serial.println("Computed offsets exceed the register range.");
    return false;
  }

  Serial.println("Verification pose. Choose a new orientation and stay still until done.");
  Sample before;
  if (!capturePose(poses, poses.size(), before)) {
    return false;
  }
  writeOffsets(offsets);
  if (!offsetsAreApplied(offsets) || !verifyPose(accelBias, before)) {
    Serial.println("Offsets failed verification.");
    return false;
  }

  constexpr char axes[] = "XYZ";
  Serial.println("Verified IMU offset registers:");
  for (size_t axis = 0; axis < kAxes; ++axis) {
    Serial.printf("#define %c_ACCEL_OFFSET %d\n", axes[axis], offsets.accel[axis]);
  }
  for (size_t axis = 0; axis < kAxes; ++axis) {
    Serial.printf("#define %c_GYRO_OFFSET %d\n", axes[axis], offsets.gyro[axis]);
  }
  Serial.println("Calibration complete.");
  return true;
}
