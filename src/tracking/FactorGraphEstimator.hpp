#pragma once
#include <deque>
#include <vector>
#include <Eigen/Dense>
#include "core/Types.hpp"
#include "sensors/Measurement.hpp"
#include "sensors/MeasurementModel.hpp"
#include "tracking/TrackerParams.hpp"

namespace sfsim {

class Sensor;

// Sliding-window Gaussian factor graph over the last N scans, state [x y z vx vy vz].
// x / P always hold the latest-state estimate, so it is a drop-in for EKF.
//
// predict() propagates x/P in place. A node is committed on the first update() of a scan
// (detected by m.time), so the window is N scans, not N ticks.
//
// Within a scan, update() only does a cheap last-node (EKF-style) update of x/P so gating sees
// the new evidence. The full window solve runs once per scan: call finalizeScan() after the
// scan's last update. If you don't, it runs lazily on the next predict()/new-scan update().
class FactorGraphEstimator {
 public:
  struct MeasFactor {
    Measurement m;
    MeasurementModel model;   // copy of the sensor's model (cheap: type + static pointer)
    Mat3 Rinv;
    Vec3 world;               // measurement in world coordinates (for the GUI)
    bool robust = false;      // whether the factor has been robustified
    float robust_thresh = 0.5; // less than this weight is classed as robustified
  };
  struct PriorFactor {                      // a shared prior: energy 0.5 (x_node - x)' L (x_node - x)
    double t = 0;
    Vec6 x = Vec6::Zero();
    Mat6 L = Mat6::Zero();
    uint32_t origin_node = 0, origin_id = 0;   // (GUI tag) which neighbour track this prior came from
  };
  struct FusedWindow {                      // a window as plain data (GUI overlay)
    struct Meas { uint32_t node = 0; Vec3 world = Vec3::Zero(); bool robust = false; };
    struct Prior { uint32_t node = 0; Vec3 pos = Vec3::Zero(); uint32_t origin_node = 0, origin_id = 0; };
    std::vector<Vec3> node_pos;
    std::vector<Meas> meas;
    std::vector<Prior> priors;
  };
  struct Node {
    double t = 0;
    Vec6 x = Vec6::Zero();                 // current linearisation point / estimate
    Mat6 F_in = Mat6::Identity();          // motion factor from the previous node: x_k = F x_{k-1}
    Mat6 W_in = Mat6::Zero();              //   ... with information matrix Q^-1
    Mat6 FtW = Mat6::Zero();               // F_in' W_in    (static: set when the node is created)
    Mat6 FtWF = Mat6::Zero();              // F_in' W_in F_in
    std::vector<MeasFactor> meas;
    std::vector<PriorFactor> priors;       // fused-view copies only; always empty in the own-only graph
    // Cached measurement contribution, linearised at x_lin: H = sum J'WJ, b = sum J'W r (at x_lin).
    // At another x near x_lin the gradient is b - H (x - x_lin) (Gauss-Newton consistent).
    Mat6 Hm = Mat6::Zero();
    Vec6 bm = Vec6::Zero();
    Vec6 x_lin = Vec6::Zero();
    bool cache_valid = false;
  };

  Vec6 x = Vec6::Zero();
  Mat6 P = Mat6::Identity();

  explicit FactorGraphEstimator(const TrackerParams& tp) : tp_(&tp) {}

  void predict(double dt, double q_accel);
  double gateDistance(const Measurement& m, const Sensor& sensor) const;
  void update(const Measurement& m, const Sensor& sensor);
  void finalizeScan();   // full window solve if anything was added since the last one

  // Own-evidence posterior of the newest node for sharing: (t, x, L), L = the final pivot of the
  // window solve (its marginal information, no inversion). False if there is no solved node.
  bool exportPosterior(double& t, Vec6& x, Mat6& L);
  // Fused view: solve a COPY of the window with the priors inserted at their stamps, then predict to `now`.
  // This graph is untouched. False if no prior could be inserted (e.g. all older than the window front).
  // If `win` is given it receives the solved copy's nodes and factors.
  bool fuse(const std::vector<PriorFactor>& priors, double now, Vec6& x, Mat6& P, FusedWindow* win = nullptr) const;
  FusedWindow snapshotWindow() const;   // this (own-only) graph as plain data

  const std::deque<Node>& window() const { return nodes_; }

 private:
  double kernelWeight(double mahalanobis) const;
  void cheapUpdate(const Measurement& m, const Sensor& sensor);
  void refreshCache(Node& n) const;   // rebuild n's measurement block if stale or moved past the threshold
  void assemble();                    // fill D_, U_, b_ (block-tridiagonal Hessian and gradient)
  void solve();
  bool insertPrior(const PriorFactor& p);   // fused-view copies only
  void marginaliseOldest();

  const TrackerParams* tp_;       // lives in Simulation (heap), read live so GUI edits apply
  std::deque<Node> nodes_;
  // Prior on nodes_.front(): energy 0.5 d'L d - eta'd, with d = x - prior_x_ (linearisation point).
  Vec6 prior_x_ = Vec6::Zero();
  Mat6 prior_L_ = Mat6::Zero();
  Vec6 prior_eta_ = Vec6::Zero();
  double psd_ = 0;   // acceleration-noise PSD = q_accel (set in predict)
  bool dirty_ = false;   // measurements added since the last full solve

  // Schur complement of node 0 onto node 1, a by-product of the last solve's forward sweep.
  bool marg_valid_ = false;
  Mat6 marg_L_ = Mat6::Zero();
  Vec6 marg_eta_ = Vec6::Zero();
  Vec6 marg_x1_ = Vec6::Zero();   // node 1's estimate the by-product was linearised at

  // Block-tridiagonal scratch, reused between solves (no per-solve allocation once warm).
  std::vector<Mat6> D_, U_, Dp_, G_;
  std::vector<Vec6> b_, bp_, g_, d_;
  std::vector<Eigen::LDLT<Mat6>> ldl_;
};

}  // namespace sfsim
