#pragma once

namespace balancio {

// Nonlinear MPC with the model, cost and duty limits of balancio-gz's balancio_control/nmpc.py, in single
// precision: the ESP32 has no double-precision hardware, which rules out acados.
//
// Real-time iterations of box-constrained differential dynamic programming: each one linearizes the
// model along the last solution, solves the quadratic problem stage by stage within the duty limits,
// and rolls the nonlinear model forward. The solution carries over to the next call.
// The duty-rate limit of nmpc.py is left out: at 300 / s it never binds. The pitch limit is a penalty.
//
// State: x, theta, psi and their rates. Input: left and right duty.
class MpcSolver {
public:
  static constexpr int NX = 6, NU = 2, NZ = NX + NU; // z = state and previous duty
  static constexpr int N = 10;

  void reset();

  // ref: N + 1 states. cruise: duty that costs nothing. Returns the first duties.
  const float *solve(const float x0[NX], const float ref[N + 1][NX], const float previous[NU],
                     float cruise, int iterations = 1);

  // Start the next solve from this solution moved one stage on. Call it once per stage, 20 ms.
  void shift();

  // Model step of length h, for predicting over the input delay.
  static void simulate(const float *x, const float *u, float h, float *next);

private:
  void step(int, const float *z, const float *u, float *next);

  void backward(const float ref[N + 1][NX], float cruise);

  // min 1/2 d' [a b; b c] d + [p q] d with -1 <= u + d <= 1: try the free optimum, then the edges.
  void solveBox(int k, float a, float b, float c, float p, float q, bool free[NU]);

  // Feedback gains; a duty at its limit doesn't react.
  void gains(int k, const float H[NX + NU][NX + NU], const float Hup[NU], const bool free[NU]);

  void forward();

  float z_[N + 1][NZ]{};
  float u_[N][NU]{};
  float d_[N][NU]{};
  float K_[N][NU][NZ]{};
  float first_[NU]{};
};

} // namespace balancio
