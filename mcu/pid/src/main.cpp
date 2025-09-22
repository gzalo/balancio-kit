#include "config.h"
#include "dc_motor.h"
#include "imu.h"
#include <PID_v1.h>
#include "state.h"
#include "timer.h"
#include "ble.h"
#include "target.h"

int timeControl;

State *state;
Imu *imu;
Motors *motors;

bool enabled = false;
Target target = {0, 0};

double yawInput, yawOutput, yawSetpoint;
double pitchInput, pitchOutput, pitchSetpoint;

PID yawControl(&yawInput, &yawOutput, &yawSetpoint, KP_YAW, KI_YAW, KD_YAW, DIRECT);
PID pitchControl(&pitchInput, &pitchOutput, &pitchSetpoint, KP_PITCH, KI_PITCH, KD_PITCH, DIRECT);

void setup() {
  // UART PC connection
  Serial.begin(115200);

  motors = new Motors();
  motors->init();

  imu = new Imu();
  imu->setup();

  state = new State();
  state->pitch = 0;

  timerInit();

  // Angle initialization
  timeControl = micros();

  pinMode(PIN_LEDR, OUTPUT);
  pinMode(PIN_LEDG, OUTPUT);
  pinMode(PIN_LEDB, OUTPUT);
  pinMode(PIN_ENABLE_BUTTON, INPUT_PULLUP);

  bleInit();

  yawControl.SetOutputLimits(-255, 255);
  pitchControl.SetOutputLimits(-255, 255);
  yawControl.SetSampleTime(5);
  pitchControl.SetSampleTime(5);
}

void loop() {
  if (!controlFlag) {
    return;
  }
  controlFlag = false;

  if (digitalRead(PIN_ENABLE_BUTTON) == 0) {
    enabled = !enabled;
    delay(200);
  }

  if (!enabled) {
    motors->stop();
    digitalWrite(PIN_LEDR, LOW);
    return;
  }

  float unused = 0.0f;
  imu->getYPR(state->yaw, unused, state->pitch);

  if (!state->isPitchWithinRange()) {
    bleNotifyStatus(true);
    motors->stop();
    target.yaw = state->yaw;

    // Reset PID
    digitalWrite(PIN_LEDR, HIGH);
    yawControl.SetMode(MANUAL);
    pitchControl.SetMode(MANUAL);
  } else {
    yawControl.SetMode(AUTOMATIC);
    pitchControl.SetMode(AUTOMATIC);
    bleNotifyStatus(false);
    //target.pitch = 1.5707;

    bleUpdateTarget(&target);

    /*float p, i, d;
    bleUpdateTarget(&p, &i, &d);
    pitchControl.SetTunings(p, i, d);*/

    pitchSetpoint = target.pitch;
    yawSetpoint = target.yaw;

    pitchInput = state->pitch;
    yawInput = state->yaw;

    pitchControl.Compute();
    yawControl.Compute();

    float pwm = pitchOutput;
    yawOutput = target.yaw;

    motors->leftMotor(pwm - int(yawOutput));  // -255 to 255
    motors->rightMotor(pwm + int(yawOutput)); // -255 to 255

    //bleSendParams (state->pitch, pwm);

    digitalWrite(PIN_LEDR, LOW);
  }

  Serial.print("  targetPitch: ");
  Serial.print(target.pitch);
  Serial.print("  targetYaw: ");
  Serial.print(target.yaw);
  Serial.print(" pitch: ");
  Serial.print(state->pitch);
  Serial.print(" yaw: ");
  Serial.print(state->yaw);
  Serial.print(" Loop time: ");
  Serial.println(micros() - timeControl);

  timeControl = micros();
}
