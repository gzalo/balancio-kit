#pragma once

namespace balancio::control {

/// Solves the planning problem of the MPC: which duties, over the next N stages of 20 ms, bring the robot
/// closest to the reference with the least effort.
///
/// The model, cost and duty limits are those of balancio-gz's balancio_control/nmpc.py, in single
/// precision: the ESP32 has no double-precision hardware, which rules out acados. Its duty-rate limit is
/// left out, as at 300 / s it never binds. Its pitch limit is a penalty here.
///
/// The method is box-constrained differential dynamic programming. Each iteration linearizes the model along
/// the last plan, solves the resulting quadratic problem from the last stage to the first within the duty
/// limits (backward), and rolls the real model forward with the result (forward). One iteration per sample
/// is enough, because each plan starts from the one before.
class MpcSolver {
public:
  /// What the model's state holds, in order.
  enum StateIndex { kPosition, kLean, kHeading, kSpeed, kLeanRate, kTurnRate };

  static constexpr int NX = 6;       ///< Size of the state
  static constexpr int NU = 2;       ///< Size of the input: left and right duty
  static constexpr int NZ = NX + NU; ///< The state and the duties before it, whose change has a cost
  static constexpr int N = 10;       ///< Stages of the plan

  /// Forgets the last plan.
  void reset();

  /// Improves the plan.
  /// @param x0          The state now
  /// @param ref         The wanted state at each stage, now included
  /// @param previous    The duties before these
  /// @param cruise      The duty that costs nothing: what the wanted speed takes
  /// @param iterations  More get closer to the best plan, and take longer
  /// @return the NU duties of the first stage, valid until the next call
  const float *solve(const float x0[NX], const float ref[N + 1][NX], const float previous[NU], float cruise,
                     int iterations = 1);

  /// Moves the plan on by one stage. Call it every 20 ms, so that the next solve() starts from a good guess.
  void shift();

  /// What the model says the state will be.
  /// @param x         The state now
  /// @param u         The duties until then
  /// @param duration  [s]
  /// @param next      Where to write the result
  static void simulate(const float x[NX], const float u[NU], float duration, float next[NX]);

private:
  void step(const float *z, const float *u, float *next);
  void backward(const float ref[N + 1][NX], float cruise);
  void solveBox(int k, float a, float b, float c, float p, float q, bool free[NU]);
  void gains(int k, const float H[NX + NU][NX + NU], const float Hup[NU], const bool free[NU]);
  void forward();

  float z_[N + 1][NZ]{};  // The plan: state and previous duties at each stage
  float u_[N][NU]{};      // The plan: duties of each stage
  float d_[N][NU]{};      // Change of the duties that the last iteration found
  float K_[N][NU][NZ]{};  // And how they react to a change of z
  float first_[NU]{};     // What solve() returns
};

} // namespace balancio::control
