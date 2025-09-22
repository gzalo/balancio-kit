#pragma once

class State {
public:
  State();
  ~State();

  float pitch;
  float yaw;

  bool isPitchWithinRange() const {
    return (pitch-1.5707) >= -pitchLimit_ && (pitch-1.5707) <= pitchLimit_;
  }

private:
  float pitchLimit_;
};
