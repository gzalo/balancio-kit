#pragma once

#include "config.h"

class State {
public:
  State();
  ~State();

  float pitch;
  float yaw;

  bool isPitchWithinRange() const {
    return pitch >= kUprightPitch - pitchLimit_ && pitch <= kUprightPitch + pitchLimit_;
  }

private:
  float pitchLimit_;
};
