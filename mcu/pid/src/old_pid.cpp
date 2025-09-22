#include "old_pid.h"
#include "config.h"
#include <algorithm>

PID::PID(float kp, float ki, float kd, float sumConstraint) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  sumConstraint_ = sumConstraint;

  bufferIndex_ = 0;
    sampleCount_ = 0;
    
    // Initialize buffer to zero
    for (int i = 0; i < DERIVATIVE_SAMPLES; i++) {
        derivativeHistory_[i] = 0.0f;
    }
}

float PID::update(float currentState, float targetState) {
  error_ = currentState - targetState;
  errorSum_ += error_;
  errorSum_ = std::max(-sumConstraint_, std::min(sumConstraint_, errorSum_));

  float currentDerivative = (error_ - prevState_) / LOOP_PERIOD;

  // Store in circular buffer
  derivativeHistory_[bufferIndex_] = currentDerivative;
  bufferIndex_ = (bufferIndex_ + 1) % DERIVATIVE_SAMPLES;
  
  // Track how many samples we have (up to DERIVATIVE_SAMPLES)
  if (sampleCount_ < DERIVATIVE_SAMPLES) {
      sampleCount_++;
  }
  
  // Calculate smoothed derivative (average of available samples)
  float derivativeSum = 0.0f;
  for (int i = 0; i < sampleCount_; i++) {
      derivativeSum += derivativeHistory_[i];
  }
  float smoothedDerivative = derivativeSum / sampleCount_;

  out = kp_ * (error_) + ki_ * (errorSum_)*LOOP_PERIOD +
        kd_ * (smoothedDerivative);
  prevState_ = error_;
  return out;
}

void PID::reset(float previousState) {
  errorSum_ = 0.0;
  prevState_ = previousState;

  // Clear the derivative history buffer
    for (int i = 0; i < DERIVATIVE_SAMPLES; i++) {
        derivativeHistory_[i] = 0.0f;
    }

    sampleCount_ = 0;
}
