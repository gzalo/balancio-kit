#pragma once

#define BALANCIO_BOARD

// PID Constants
#ifdef BALANCIO_BOARD
#define KP_PITCH 700.0
#define KI_PITCH 3500.0
#define KD_PITCH 6.0
#define KP_YAW 80.0
#define KI_YAW 10.0
#define KD_YAW 5.0

#else
#define KP_PITCH 2000
#define KI_PITCH 22000
#define KD_PITCH 20.0
#define KP_YAW 2.0
#define KI_YAW 0.0
#define KD_YAW 0.05
#endif

#define LOOP_PERIOD 0.01 // Loop period in seconds (100 Hz)
constexpr float kUprightPitch = 1.5707f;

// Board 2 calibration for reference (X, Y, Z).
// Accelerometer (1279, 1353, 1361), gyroscope (-35, 76, 28).
// Active board calibration
#define X_ACCEL_OFFSET 1284
#define Y_ACCEL_OFFSET 1305
#define Z_ACCEL_OFFSET 1462
#define X_GYRO_OFFSET -27
#define Y_GYRO_OFFSET 62
#define Z_GYRO_OFFSET -2

#define PIN_MOTOR_ENABLE 23 // DRV8833 nSLEEP, shared by both motors
#define PIN_IN1 22
#define PIN_IN2 21
#define PIN_IN3 19
#define PIN_IN4 18

#define PIN_BATTERY_SENSE 36 // VIN through 100k/33k

#define PIN_SDA 26
#define PIN_SCL 27

#define PIN_ENABLE_BUTTON 0

// Only for new board
#define PIN_LEDR 13
#define PIN_LEDG 14
#define PIN_LEDB 12
