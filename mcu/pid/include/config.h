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

// Accelerometer offsets obtained from the calibration process
// la 2
#define X_ACCEL_OFFSET 1279
#define Y_ACCEL_OFFSET 1353
#define Z_ACCEL_OFFSET 1361
#define X_GYRO_OFFSET -35
#define Y_GYRO_OFFSET 76
#define Z_GYRO_OFFSET 28
// la 1
#define X_ACCEL_OFFSET -607
#define Y_ACCEL_OFFSET 1675
#define Z_ACCEL_OFFSET 2083
#define X_GYRO_OFFSET 58
#define Y_GYRO_OFFSET -19
#define Z_GYRO_OFFSET -10

#define PIN_ENA 23
#define PIN_IN1 22
#define PIN_IN2 21
#define PIN_IN3 19
#define PIN_IN4 18
#define PIN_ENB 5

#define PIN_SDA 26
#define PIN_SCL 27

#define PIN_ENABLE_BUTTON 0

// Only for new board
#define PIN_LEDR 13
#define PIN_LEDG 14
#define PIN_LEDB 12
