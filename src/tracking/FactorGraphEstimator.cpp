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

inline Mat6 sym(const Mat6& A) { return 0.5 * (A + A.transpose()); }

}  // namespace

// ---------------------------------------------------------------- EKF-like interface
void FactorGraphEstimator::predict(double dt, double q) {
  finalizeScan();  // settle the previous scan's window solve before propagating from it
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

void FactorGraphEstimator::finalizeScan() {
  if (!dirty_) return;
  solve();
  dirty_ = false;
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
    marg_valid_ = false;
  } else if (m.time > nodes_.back().t + 1e-9) {
    // First update of a new scan: commit a node, linked by a motion factor.
    Node n;
    n.t = m.time;
    Mat6 Q;
    motionModel(m.time - nodes_.back().t, psd_, n.F_in, Q);
    if (dirty_) {   // previous scan not solved yet (finalizeScan not called, no predict in between)
      solve();
      dirty_ = false;
      x = n.F_in * x;
      P = n.F_in * P * n.F_in.transpose() + Q;
    }
    n.x = x;
    n.W_in = information(Q);
    n.FtW = n.F_in.transpose() * n.W_in;
    n.FtWF = n.FtW * n.F_in;
    nodes_.push_back(std::move(n));
    const size_t N = static_cast<size_t>(std::max(1, tp_->fg_window));
    while (nodes_.size() > N) marginaliseOldest();
  }

  const MeasurementModel& model = sensor.model();
  Node& back = nodes_.back();
  back.meas.push_back(MeasFactor{m, model, information(m.R),
                                 model.Meas2World(m.pose.position, m.pose.orientation, m.z)});
  back.cache_valid = false;
  cheapUpdate(m, sensor);
  dirty_ = true;
}

// Last-node-only update: the past is held fixed, so this is an EKF update of (x, P) with the
// measurement noise inflated by the robust-kernel weight. The window solve refines it later.
void FactorGraphEstimator::cheapUpdate(const Measurement& m, const Sensor& sensor) {
  MeasFactor& f = nodes_.back().meas.back();
  const Vec3 r = f.model.Residual(f.m.z, f.model.World2Meas(f.m.pose.position, f.m.pose.orientation,
                                                            Vec3(x.head<3>())));
  const double w = kernelWeight(std::sqrt(std::max(0.0, r.dot(f.Rinv * r))));
  if (w > 1e-9) {
    EKF e;
    e.x = x;
    e.P = P;
    Measurement mw = m;
    mw.R = m.R / w;
    e.update(mw, sensor);
    x = e.x;
    P = e.P;
  }
  nodes_.back().x = x;   // warm start for the window solve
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

// Measurement factors, robustified by IRLS: the weight is fixed at each (re)linearisation.
// Rebuilt only when the node gained a measurement or its estimate moved past the threshold.
void FactorGraphEstimator::refreshCache(Node& n) const {
  if (n.cache_valid) {
    const Eigen::VectorXd& thr = tp_->fg_relin_threshold;
    bool moved = false;
    for (int i = 0; i < 6 && !moved; ++i) {
      const double lim = i < thr.size() ? thr(i) : 0.0;
      moved = std::abs(n.x(i) - n.x_lin(i)) > lim;
    }
    if (!moved) return;
  }
  Mat6 H = Mat6::Zero();
  Vec6 b = Vec6::Zero();
  const Vec3 pos = n.x.head<3>();
  for (MeasFactor& f : n.meas) {
    const Vec3 r = f.model.Residual(f.m.z, f.model.World2Meas(f.m.pose.position, f.m.pose.orientation, pos));
    Mat36 Hm = Mat36::Zero();
    Hm.leftCols<3>() = f.model.World2MeasJacobian(f.m.pose.position, f.m.pose.orientation, pos);
    const double w = kernelWeight(std::sqrt(std::max(0.0, r.dot(f.Rinv * r))));
    f.robust = w < f.robust_thresh; // classed as robustified if weight significantly reduced (distance is large)
    const Mat63 HtW = w * Hm.transpose() * f.Rinv;
    H += HtW * Hm;
    b += HtW * r;
  }
  n.Hm = H;
  n.bm = b;
  n.x_lin = n.x;
  n.cache_valid = true;
}

// Block-tridiagonal normal equations H d = b. Diagonal blocks D_[k], upper blocks U_[k] = H(k, k+1).
// Prior, motion Hessians (FtW, FtWF, W_in) and measurement blocks (cached) are reused as stored;
// only the residual-dependent gradient terms are recomputed.
void FactorGraphEstimator::assemble() {
  const size_t K = nodes_.size();
  D_.resize(K);
  U_.resize(K - 1);
  b_.resize(K);
  for (size_t k = 0; k < K; ++k) {
    Node& n = nodes_[k];
    refreshCache(n);
    D_[k] = n.Hm;
    b_[k] = n.bm - n.Hm * (n.x - n.x_lin);
    for (const PriorFactor& pf : n.priors) {   // fused-view copies only
      D_[k] += pf.L;
      b_[k] += pf.L * (pf.x - n.x);
    }
  }
  D_[0] += prior_L_;
  b_[0] += prior_eta_ - prior_L_ * (nodes_[0].x - prior_x_);
  for (size_t k = 1; k < K; ++k) {
    const Node& a = nodes_[k - 1];
    const Node& c = nodes_[k];
    const Vec6 r = c.x - c.F_in * a.x;
    D_[k - 1] += c.FtWF;
    U_[k - 1] = -c.FtW;
    D_[k] += c.W_in;
    b_[k - 1] += c.FtW * r;
    b_[k] -= c.W_in * r;
  }
}

// ---------------------------------------------------------------- solve / marginalise
// Gauss-Newton on the whole window. Each iteration is a block-tridiagonal LDLT sweep, O(K 6^3).
// The sweep also yields (a) P: the last node's final pivot is its marginal information, and
// (b) the Schur complement of node 0 onto node 1 (kept for marginaliseOldest()).
void FactorGraphEstimator::solve() {
  const size_t K = nodes_.size();
  Dp_.resize(K);
  bp_.resize(K);
  G_.resize(K);
  g_.resize(K);
  d_.resize(K);
  ldl_.resize(K);

  const int iters = std::max(1, tp_->fg_iterations);
  for (int it = 0; it < iters; ++it) {          // warm-started from the current nodes
    assemble();

    for (size_t k = 0; k < K; ++k) {            // forward elimination
      Mat6 Dk = D_[k];
      Vec6 bk = b_[k];
      if (k > 0) {
        Dk -= U_[k - 1].transpose() * G_[k - 1];
        bk -= U_[k - 1].transpose() * g_[k - 1];
      }
      Dp_[k] = sym(Dk);
      bp_[k] = bk;
      ldl_[k].compute(Dp_[k]);
      if (k + 1 < K) {
        G_[k] = ldl_[k].solve(U_[k]);
        g_[k] = ldl_[k].solve(bk);
      }
      if (k == 0) {                             // eliminating node 0 == the marginalisation Schur complement
        marg_valid_ = K >= 2;
        if (marg_valid_) {
          const Node& c = nodes_[1];
          const Vec6 r = c.x - c.F_in * nodes_[0].x;
          marg_L_ = sym(c.W_in - U_[0].transpose() * G_[0]);
          marg_eta_ = -c.W_in * r - U_[0].transpose() * g_[0];
          marg_x1_ = c.x;                       // linearisation point of marg_eta_
        }
      }
    }

    d_[K - 1] = ldl_[K - 1].solve(bp_[K - 1]);  // back substitution
    for (size_t k = K - 1; k-- > 0;) d_[k] = g_[k] - G_[k] * d_[k + 1];

    double step = 0.0;
    for (size_t k = 0; k < K; ++k) {
      nodes_[k].x += d_[k];
      step = std::max(step, d_[k].cwiseAbs().maxCoeff());
    }
    if (step < tp_->fg_tol) break;
  }

  // P comes from the last sweep (linearisation point of the final iteration): no extra build/solve.
  P = sym(ldl_[K - 1].solve(Mat6::Identity()));
  x = nodes_.back().x;
}

// ---------------------------------------------------------------- sharing
bool FactorGraphEstimator::exportPosterior(double& t, Vec6& xo, Mat6& Lo) {
  finalizeScan();
  if (nodes_.empty() || Dp_.size() != nodes_.size()) return false;
  t = nodes_.back().t;
  xo = nodes_.back().x;
  Lo = Dp_.back();
  return true;
}

// Attach a prior at the node within fg_node_snap_s of its stamp, else create a node at the stamp:
// between two nodes by splitting their motion factor (F and Q compose exactly), or after the newest
// node by a forward motion factor. Older than the window front: cannot be represented, dropped.
bool FactorGraphEstimator::insertPrior(const PriorFactor& p) {
  if (nodes_.empty()) return false;
  const double tol = tp_->fg_node_snap_s;
  if (p.t < nodes_.front().t - tol) return false;

  size_t snapTo = nodes_.size();
  double bd = tol;
  for (size_t k = 0; k < nodes_.size(); ++k) {
    const double d = std::abs(nodes_[k].t - p.t);
    if (d <= bd) { bd = d; snapTo = k; }
  }
  if (snapTo < nodes_.size()) { nodes_[snapTo].priors.push_back(p); return true; }

  Node m;
  m.t = p.t;
  Mat6 Q;
  if (p.t > nodes_.back().t) {                  // newer than every node: forward motion factor
    const Node& a = nodes_.back();
    motionModel(p.t - a.t, psd_, m.F_in, Q);
    m.x = m.F_in * a.x;
    m.W_in = information(Q);
    m.FtW = m.F_in.transpose() * m.W_in;
    m.FtWF = m.FtW * m.F_in;
    m.priors.push_back(p);
    nodes_.push_back(std::move(m));
    return true;
  }
  size_t c = 1;                                  // first node after p.t (p.t is past the front, before the back)
  while (nodes_[c].t < p.t) ++c;
  Node& a = nodes_[c - 1];
  Node& cn = nodes_[c];
  motionModel(p.t - a.t, psd_, m.F_in, Q);       // a -> m
  m.x = m.F_in * a.x;
  m.W_in = information(Q);
  m.FtW = m.F_in.transpose() * m.W_in;
  m.FtWF = m.FtW * m.F_in;
  motionModel(cn.t - p.t, psd_, cn.F_in, Q);     // m -> c replaces a -> c
  cn.W_in = information(Q);
  cn.FtW = cn.F_in.transpose() * cn.W_in;
  cn.FtWF = cn.FtW * cn.F_in;
  m.priors.push_back(p);
  nodes_.insert(nodes_.begin() + static_cast<std::ptrdiff_t>(c), std::move(m));   // invalidates a, cn
  return true;
}

bool FactorGraphEstimator::fuse(const std::vector<PriorFactor>& priors, double now, Vec6& xo, Mat6& Po,
                                FusedWindow* win) const {
  FactorGraphEstimator f = *this;               // priors live only in this copy
  bool any = false;
  for (const PriorFactor& p : priors) any = f.insertPrior(p) || any;
  if (!any) return false;
  f.solve();
  if (win) *win = f.snapshotWindow();
  xo = f.nodes_.back().x;
  Po = f.P;
  const double dt = now - f.nodes_.back().t;
  if (dt > 0.0) {                               // the newest node may be older than `now`
    Mat6 F, Q;
    motionModel(dt, psd_, F, Q);
    xo = F * xo;
    Po = F * Po * F.transpose() + Q;
  }
  return true;
}

FactorGraphEstimator::FusedWindow FactorGraphEstimator::snapshotWindow() const {
  FusedWindow w;
  for (size_t k = 0; k < nodes_.size(); ++k) {
    const Node& n = nodes_[k];
    const uint32_t id = static_cast<uint32_t>(k);
    w.node_pos.push_back(Vec3(n.x.head<3>()));
    for (const MeasFactor& m : n.meas) w.meas.push_back({id, m.world, m.robust});
    for (const PriorFactor& p : n.priors) w.priors.push_back({id, Vec3(p.x.head<3>()), p.origin_node, p.origin_id});
  }
  return w;
}

// Eliminate node 0 by Schur complement. Only the factors touching it are used: the prior,
// its measurement factors and the motion factor to node 1. All of them are then dropped and
// the result replaces the prior on node 1, so nothing is counted twice.
void FactorGraphEstimator::marginaliseOldest() {
  Mat6 L;
  Vec6 eta, x1;
  if (marg_valid_) {                  // reuse the last solve's elimination of node 0
    L = marg_L_;
    eta = marg_eta_;
    x1 = marg_x1_;
  } else {                            // no usable sweep (e.g. window of 1): same maths from cached blocks
    Node& a = nodes_[0];
    const Node& c = nodes_[1];
    refreshCache(a);
    const Mat6 Haa = prior_L_ + a.Hm + c.FtWF;
    const Mat6 Hac = -c.FtW;
    const Vec6 r = c.x - c.F_in * a.x;
    const Vec6 ba = prior_eta_ - prior_L_ * (a.x - prior_x_) + a.bm - a.Hm * (a.x - a.x_lin) + c.FtW * r;
    const Vec6 bc = -c.W_in * r;
    const Eigen::LDLT<Mat6> ldl(Haa);
    L = c.W_in - Hac.transpose() * ldl.solve(Hac);
    eta = bc - Hac.transpose() * ldl.solve(ba);
    x1 = c.x;
  }
  prior_x_ = x1;                      // prior is expressed at the point its gradient was evaluated
  prior_L_ = sym(L);
  prior_eta_ = eta;
  nodes_.pop_front();
  marg_valid_ = false;                // the stored sweep referred to the old front node
}

}  // namespace sfsim
