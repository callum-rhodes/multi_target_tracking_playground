#pragma once
#include "core/Types.hpp"
#include "tracking/ExtendedKalmanFilter.hpp"

namespace sfsim::info {

inline Mat6 invSym(const Mat6& A) {
  const Mat6 inv = A.ldlt().solve(Mat6::Identity());
  return 0.5 * (inv + inv.transpose());
}

// Predict an information-form estimate (x, L = P^-1) forward by dt with the CV model.
inline void age(Vec6& x, Mat6& L, double dt, double q_accel) {
  if (dt <= 0.0) return;
  EKF f;
  f.x = x;
  f.P = invSym(L);
  f.predict(dt, q_accel);
  x = f.x;
  L = invSym(f.P);
}

// Fuse an own estimate (x, P) with summed prior information (L_sum, eta_sum = sum L_i x_i): plain information add.
inline void addInfo(Vec6& x, Mat6& P, const Mat6& L_sum, const Vec6& eta_sum) {
  const Mat6 Lown = invSym(P);
  const Mat6 Pn = invSym(Lown + L_sum);
  x = Pn * (Lown * x + eta_sum);
  P = Pn;
}

}  // namespace sfsim::info
