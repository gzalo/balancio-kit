#pragma once

namespace balancio::estimation {

/// The numbers of a Kalman filter of lean, speed and lean rate, in that order.
struct KalmanGains {
  float transition[3][3]; ///< How the state now depends on the one a sample before
  float input[3];         ///< And on the duty
  float correction[3][2]; ///< How much to trust the measured lean and lean rate over that prediction
};

} // namespace balancio::estimation
