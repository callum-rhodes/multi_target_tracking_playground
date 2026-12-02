#include "tracking/FactorGraphEstimator.hpp"

#include <algorithm>
#include <cmath>

#include "sensors/Sensor.hpp"
#include "tracking/ExtendedKalmanFilter.hpp"

namespace sfsim {

namespace {

// Continuous white-noise-acceleration CV model, `psd` = q_accel in m^2/s^5. Same Q as the EKF.
// Full rank (invertible for an information-form factor) and exactly composable, so one motion
// factor over a whole scan injects the same noise as the EKF's per-tick predicts.
void motionModel(double dt, double psd, Mat6& F, Mat6& Q) {
  F = Mat6::Identity();
  F.topRightCorner<3, 3>() = Mat3::Identity() * dt;
  const double dt2 = dt * dt, dt3 = dt2 * dt;
  Q.setZero();
  Q.topLeftCorner<3, 3>() = Mat3::Identity() * (dt3 / 3.0 * psd);
  Q.topRightCorner<3, 3>() = Mat3::Identity() * (dt2 / 2.0 * psd);
  Q.bottomLeftCorner<3, 3>() = Mat3::Identity() * (dt2 / 2.0 * psd);
  Q.bottomRightCorner<3, 3>() = Mat3::Identity() * (dt * psd);
}

template <typename M>
M information(const M& A) {
  const M inv = A.ldlt().solve(M::Identity());
  return 0.5 * (inv + inv.transpose());
}

using Mat36 = Eigen::Matrix<double, 3, 6>;
using Mat63 = Eigen::Matrix<double, 6, 3>;

}  // namespace

// ---------------------------------------------------------------- EKF-like interface
void FactorGraphEstimator::predict(double dt, double q) {
  if (dt <= 0.0) return;
  psd_ = q;        // q_accel is a true PSD, so it applies unchanged over any interval (incl. scan-level factors)
  Mat6 F, Q;
  motionModel(dt, psd_, F, Q);
  x = F * x;
  P = F * P * F.transpose() + Q;
}

double FactorGraphEstimator::gateDistance(const Measurement& m, const Sensor& sensor) const {
  EKF e;   // gating is identical to the EKF: latest propagated state, no graph change
  e.x = x;
  e.P = P;
  return e.gateDistance(m, sensor);
}

void FactorGraphEstimator::update(const Measurement& m, const Sensor& sensor) {
  if (nodes_.empty()) {
    // First evidence: the tracker-initialised (x, P) becomes the prior on node 0.
    Node n;
    n.t = m.time;
    n.x = x;
    nodes_.push_back(std::move(n));
    prior_x_ = x;
    prior_L_ = information(P);
    prior_eta_.setZero();
  } else if (m.time > nodes_.back().t + 1e-9) {
    // First update of a new scan: commit a node, linked by a motion factor.
    Node n;
    n.t = m.time;
    n.x = x;
    Mat6 Q;
    motionModel(m.time - nodes_.back().t, psd_, n.F_in, Q);
    n.W_in = information(Q);
    nodes_.push_back(std::move(n));
    const size_t N = static_cast<size_t>(std::max(1, tp_->fg_window));
    while (nodes_.size() > N) marginaliseOldest();
  }

  const MeasurementModel& model = sensor.model();
  nodes_.back().meas.push_back(MeasFactor{m, model, information(m.R),
                                          model.Meas2World(m.pose.position, m.pose.orientation, m.z)});
  solve();
}

// ---------------------------------------------------------------- factors
double FactorGraphEstimator::kernelWeight(double s) const {
  const double c = std::max(tp_->fg_kernel_param, 1e-6);
  const double u = s / c;
  switch (tp_->fg_kernel) {
    case RobustKernel::None: return 1.0;
    case RobustKernel::Huber: return s <= c ? 1.0 : c / s;
    case RobustKernel::Cauchy: return 1.0 / (1.0 + u * u);
    case RobustKernel::GemanMcClure: { const double d = 1.0 + u * u; return 1.0 / (d * d); }
    case RobustKernel::Tukey: { if (u >= 1.0) return 0.0; const double d = 1.0 - u * u; return d * d; }
  }
  return 1.0;
}

void FactorGraphEstimator::addPrior(MatrixXd& H, VectorXd& b) const {
  H.block<6, 6>(0, 0) += prior_L_;
  b.segment<6>(0) += prior_eta_ - prior_L_ * (nodes_.front().x - prior_x_);
}

// Measurement factors, robustified by IRLS: weight is recomputed at every linearisation.
void FactorGraphEstimator::addMeas(MatrixXd& H, VectorXd& b, const Node& n, int i) const {
  for (const MeasFactor& f : n.meas) {
    const Vec3 pos = n.x.head<3>();
    const Vec3 r = f.model.Residual(f.m.z, f.model.World2Meas(f.m.pose.position, f.m.pose.orientation, pos));
    Mat36 Hm = Mat36::Zero();
    Hm.leftCols<3>() = f.model.World2MeasJacobian(f.m.pose.position, f.m.pose.orientation, pos);
    const double w = kernelWeight(std::sqrt(std::max(0.0, r.dot(f.Rinv * r))));
    const Mat63 HtW = w * Hm.transpose() * f.Rinv;
    H.block<6, 6>(6 * i, 6 * i) += HtW * Hm;
    b.segment<6>(6 * i) += HtW * r;
  }
}

// Motion factor r = x_c - F x_a (quadratic, no kernel). Blocks i (a) and i+1 (c).
void FactorGraphEstimator::addMotion(MatrixXd& H, VectorXd& b, const Node& a, const Node& c, int i) const {
  const Mat6& F = c.F_in;
  const Mat6& W = c.W_in;
  const Vec6 r = c.x - F * a.x;
  const Mat6 FtW = F.transpose() * W;
  H.block<6, 6>(6 * i, 6 * i) += FtW * F;
  H.block<6, 6>(6 * i, 6 * (i + 1)) -= FtW;
  H.block<6, 6>(6 * (i + 1), 6 * i) -= FtW.transpose();
  H.block<6, 6>(6 * (i + 1), 6 * (i + 1)) += W;
  b.segment<6>(6 * i) += FtW * r;
  b.segment<6>(6 * (i + 1)) -= W * r;
}

void FactorGraphEstimator::build(MatrixXd& H, VectorXd& b) const {
  H.setZero();
  b.setZero();
  addPrior(H, b);
  for (size_t k = 0; k < nodes_.size(); ++k) {
    addMeas(H, b, nodes_[k], static_cast<int>(k));
    if (k > 0) addMotion(H, b, nodes_[k - 1], nodes_[k], static_cast<int>(k) - 1);
  }
}

// ---------------------------------------------------------------- solve / marginalise
void FactorGraphEstimator::solve() {
  const int K = static_cast<int>(nodes_.size());
  const int n = 6 * K;
  MatrixXd H(n, n);
  VectorXd b(n);

  const int iters = std::max(1, tp_->fg_iterations);
  for (int it = 0; it < iters; ++it) {          // Gauss-Newton, warm-started from the current nodes
    build(H, b);
    const VectorXd d = H.ldlt().solve(b);
    for (int k = 0; k < K; ++k) nodes_[k].x += d.segment<6>(6 * k);
    if (d.lpNorm<Eigen::Infinity>() < 1e-8) break;
  }

  build(H, b);                                   // Hessian at the final linearisation point
  MatrixXd E = MatrixXd::Zero(n, 6);
  E.bottomRows<6>().setIdentity();
  const MatrixXd X = H.ldlt().solve(E);          // last 6 columns of H^-1
  const Mat6 S = X.bottomRows<6>();
  P = 0.5 * (S + S.transpose());
  x = nodes_.back().x;
}

// Eliminate node 0 by Schur complement. Only the factors touching it are used: the prior,
// its measurement factors and the motion factor to node 1. All of them are then dropped and
// the result replaces the prior on node 1, so nothing is counted twice.
void FactorGraphEstimator::marginaliseOldest() {
  MatrixXd H = MatrixXd::Zero(12, 12);
  VectorXd b = VectorXd::Zero(12);
  addPrior(H, b);
  addMeas(H, b, nodes_[0], 0);
  addMotion(H, b, nodes_[0], nodes_[1], 0);

  const Mat6 Haa = H.block<6, 6>(0, 0), Hac = H.block<6, 6>(0, 6);
  const Mat6 Hca = H.block<6, 6>(6, 0), Hcc = H.block<6, 6>(6, 6);
  const Vec6 ba = b.segment<6>(0), bc = b.segment<6>(6);

  const Eigen::LDLT<Mat6> ldl(Haa);
  const Mat6 L = Hcc - Hca * ldl.solve(Hac);
  const Vec6 eta = bc - Hca * ldl.solve(ba);

  prior_x_ = nodes_[1].x;                        // prior is expressed at node 1's current estimate
  prior_L_ = 0.5 * (L + L.transpose());
  prior_eta_ = eta;
  nodes_.pop_front();
}

}  // namespace sfsim
