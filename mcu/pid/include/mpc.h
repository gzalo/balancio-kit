#pragma once

#include <algorithm>
#include <cmath>
#include <cstring>

#include "mpc_weights.h"
extern "C" {
#include "mpc_model.h"
}

// Nonlinear MPC with the model, cost and duty limits of balancio-gz's balancio_control/nmpc.py, in single
// precision: the ESP32 has no double-precision hardware, which rules out acados.
//
// Real-time iterations of box-constrained differential dynamic programming: each one linearizes the
// model along the last solution, solves the quadratic problem stage by stage within the duty limits,
// and rolls the nonlinear model forward. The solution carries over to the next call.
// The duty-rate limit of nmpc.py is left out: at 300 / s it never binds. The pitch limit is a penalty.
//
// State: x, theta, psi and their rates. Input: left and right duty.
class Mpc {
public:
  static constexpr int NX = 6, NU = 2, NZ = NX + NU; // z = state and previous duty
  static constexpr int N = 10;
  static constexpr float kMaxTheta = 0.6f;

  void reset() { std::memset(u_, 0, sizeof(u_)); }

  // ref: N + 1 states. cruise: duty that costs nothing. Returns the first duties.
  const float *solve(const float x0[NX], const float ref[N + 1][NX], const float previous[NU],
                     float cruise, int iterations = 1) {
    std::memcpy(z_[0], x0, sizeof(float) * NX);
    std::memcpy(z_[0] + NX, previous, sizeof(float) * NU);
    for (int k = 0; k < N; ++k) step(k, z_[k], u_[k], z_[k + 1]);
    for (int i = 0; i < iterations; ++i) {
      backward(ref, cruise);
      forward();
    }
    std::memcpy(first_, u_[0], sizeof(first_));
    return first_;
  }

  // Start the next solve from this solution moved one stage on. Call it once per kDt.
  void shift() { std::memmove(u_[0], u_[1], sizeof(float) * NU * (N - 1)); }

  // Model step of length h, for predicting over the input delay.
  static void simulate(const float *x, const float *u, float h, float *next) {
    const float *arg[mpc_step_SZ_ARG] = {x, u, &h};
    float *res[mpc_step_SZ_RES] = {next};
    int iw[mpc_step_SZ_IW + 1];
    float w[mpc_step_SZ_W + 1];
    mpc_step(arg, res, iw, w, 0);
  }

private:
  void step(int, const float *z, const float *u, float *next) {
    simulate(z, u, mpc_weights::kDt, next);
    next[NX] = u[0];
    next[NX + 1] = u[1];
  }

  void backward(const float ref[N + 1][NX], float cruise) {
    using namespace mpc_weights;
    float V[NZ][NZ]{}, v[NZ]{}; // Cost to go: 1/2 dz' V dz + v' dz
    for (int i = 0; i < NX; ++i)
      for (int j = 0; j < NX; ++j) {
        V[i][j] = kQf[i][j];
        v[i] += kQf[i][j] * (z_[N][j] - ref[N][j]);
      }
    for (int k = N - 1; k >= 0; --k) {
      // F = d(next z) / d(x, u): the previous duty doesn't enter the model.
      float next[NX], F[NX][NX + NU];
      const float h = kDt;
      const float *arg[mpc_step_jac_SZ_ARG] = {z_[k], u_[k], &h};
      float *res[mpc_step_jac_SZ_RES] = {next, F[0]};
      int iw[mpc_step_jac_SZ_IW + 1];
      float w[mpc_step_jac_SZ_W + 1];
      mpc_step_jac(arg, res, iw, w, 0);

      constexpr int M = NX + NU;
      float VF[NZ][M];
      for (int i = 0; i < NZ; ++i)
        for (int j = 0; j < M; ++j) {
          float s = j >= NX ? V[i][j] : 0; // next previous-duty = u
          for (int l = 0; l < NX; ++l) s += V[i][l] * F[l][j];
          VF[i][j] = s;
        }
      float H[M][M], g[M];
      for (int i = 0; i < M; ++i) {
        for (int j = 0; j <= i; ++j) {
          float s = i >= NX ? VF[i][j] : 0;
          for (int l = 0; l < NX; ++l) s += F[l][i] * VF[l][j];
          H[i][j] = H[j][i] = s;
        }
        g[i] = i >= NX ? v[i] : 0;
        for (int l = 0; l < NX; ++l) g[i] += F[l][i] * v[l];
      }
      for (int i = 0; i < NX; ++i) {
        H[i][i] += kQ[i];
        g[i] += kQ[i] * (z_[k][i] - ref[k][i]);
      }
      const float over = std::fabs(z_[k][1]) - kMaxTheta;
      if (k > 0 && over > 0) {
        H[1][1] += kThetaPenalty;
        g[1] += std::copysign(kThetaPenalty * over, z_[k][1]);
      }
      float Hup[NU], gp[NU]; // The rate cost couples u with the previous duty, diagonally.
      for (int a = 0; a < NU; ++a) {
        const float du = u_[k][a] - z_[k][NX + a];
        H[NX + a][NX + a] += kR[a] + kRRate[a];
        g[NX + a] += kR[a] * (u_[k][a] - cruise) + kRRate[a] * du;
        Hup[a] = -kRRate[a];
        gp[a] = -kRRate[a] * du;
      }

      bool free[NU];
      solveBox(k, H[NX][NX], H[NX][NX + 1], H[NX + 1][NX + 1], g[NX], g[NX + 1], free);
      gains(k, H, Hup, free);

      // V = Hzz + K' Huz + Huz' K + K' Huu K and the matching gradient.
      float Hu[NU][NZ]; // Huz
      for (int a = 0; a < NU; ++a) {
        for (int j = 0; j < NX; ++j) Hu[a][j] = H[NX + a][j];
        for (int j = 0; j < NU; ++j) Hu[a][NX + j] = a == j ? Hup[a] : 0;
      }
      for (int i = 0; i < NZ; ++i) {
        float KH[NU];
        for (int a = 0; a < NU; ++a)
          KH[a] = K_[k][0][i] * H[NX][NX + a] + K_[k][1][i] * H[NX + 1][NX + a];
        for (int j = 0; j <= i; ++j) {
          float s = i < NX ? H[i][j] : (i == j ? kRRate[i - NX] : 0);
          for (int a = 0; a < NU; ++a)
            s += K_[k][a][i] * Hu[a][j] + (Hu[a][i] + KH[a]) * K_[k][a][j];
          V[i][j] = V[j][i] = s;
        }
        v[i] = i < NX ? g[i] : gp[i - NX];
        for (int a = 0; a < NU; ++a)
          v[i] += K_[k][a][i] * g[NX + a] + (Hu[a][i] + KH[a]) * d_[k][a];
      }
    }
  }

  // min 1/2 d' [a b; b c] d + [p q] d with -1 <= u + d <= 1: try the free optimum, then the edges.
  void solveBox(int k, float a, float b, float c, float p, float q, bool free[NU]) {
    const float lo[2] = {-1 - u_[k][0], -1 - u_[k][1]}, hi[2] = {1 - u_[k][0], 1 - u_[k][1]};
    const float det = a * c - b * b;
    float d0 = (b * q - c * p) / det, d1 = (b * p - a * q) / det;
    free[0] = free[1] = true;
    if (d0 < lo[0] || d0 > hi[0] || d1 < lo[1] || d1 > hi[1]) {
      float best = INFINITY;
      const auto consider = [&](float e0, float e1, bool f0, bool f1) {
        const float cost = 0.5f * (a * e0 * e0 + c * e1 * e1) + b * e0 * e1 + p * e0 + q * e1;
        if (cost < best) {
          best = cost;
          d0 = e0;
          d1 = e1;
          free[0] = f0;
          free[1] = f1;
        }
      };
      for (const float e : {lo[0], hi[0]}) {
        const float o = -(q + b * e) / c, clipped = std::max(lo[1], std::min(o, hi[1]));
        consider(e, clipped, false, o == clipped);
      }
      for (const float e : {lo[1], hi[1]}) {
        const float o = -(p + b * e) / a, clipped = std::max(lo[0], std::min(o, hi[0]));
        consider(clipped, e, o == clipped, false);
      }
    }
    d_[k][0] = d0;
    d_[k][1] = d1;
  }

  // Feedback gains; a duty at its limit doesn't react.
  void gains(int k, const float H[NX + NU][NX + NU], const float Hup[NU], const bool free[NU]) {
    const float a = H[NX][NX], b = H[NX][NX + 1], c = H[NX + 1][NX + 1];
    for (int j = 0; j < NZ; ++j) {
      const float p = j < NX ? H[NX][j] : (j == NX ? Hup[0] : 0);
      const float q = j < NX ? H[NX + 1][j] : (j == NX + 1 ? Hup[1] : 0);
      float k0 = 0, k1 = 0;
      if (free[0] && free[1]) {
        const float det = a * c - b * b;
        k0 = (b * q - c * p) / det;
        k1 = (b * p - a * q) / det;
      } else if (free[0]) {
        k0 = -p / a;
      } else if (free[1]) {
        k1 = -q / c;
      }
      K_[k][0][j] = k0;
      K_[k][1][j] = k1;
    }
  }

  void forward() {
    float z[NZ], next[NZ];
    std::memcpy(z, z_[0], sizeof(z));
    for (int k = 0; k < N; ++k) {
      float dz[NZ];
      for (int i = 0; i < NZ; ++i) dz[i] = z[i] - z_[k][i];
      for (int a = 0; a < NU; ++a) {
        float u = u_[k][a] + d_[k][a];
        for (int i = 0; i < NZ; ++i) u += K_[k][a][i] * dz[i];
        u_[k][a] = std::max(-1.0f, std::min(u, 1.0f));
      }
      std::memcpy(z_[k], z, sizeof(z));
      step(k, z, u_[k], next);
      std::memcpy(z, next, sizeof(z));
    }
    std::memcpy(z_[N], z, sizeof(z));
  }

  static constexpr float kThetaPenalty = 1e4f;
  float z_[N + 1][NZ]{};
  float u_[N][NU]{};
  float d_[N][NU]{};
  float K_[N][NU][NZ]{};
  float first_[NU]{};
};
