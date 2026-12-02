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
class FactorGraphEstimator {
 public:
  struct MeasFactor {
    Measurement m;
    MeasurementModel model;   // copy of the sensor's model (cheap: type + static pointer)
    Mat3 Rinv;
    Vec3 world;               // measurement in world coordinates (for the GUI)
  };
  struct Node {
    double t = 0;
    Vec6 x = Vec6::Zero();                 // current linearisation point / estimate
    Mat6 F_in = Mat6::Identity();          // motion factor from the previous node: x_k = F x_{k-1}
    Mat6 W_in = Mat6::Zero();              //   ... with information matrix Q^-1
    std::vector<MeasFactor> meas;
  };

  Vec6 x = Vec6::Zero();
  Mat6 P = Mat6::Identity();

  explicit FactorGraphEstimator(const TrackerParams& tp) : tp_(&tp) {}

  void predict(double dt, double q_accel);
  double gateDistance(const Measurement& m, const Sensor& sensor) const;
  void update(const Measurement& m, const Sensor& sensor);

  const std::deque<Node>& window() const { return nodes_; }

 private:
  using MatrixXd = Eigen::MatrixXd;
  using VectorXd = Eigen::VectorXd;

  double kernelWeight(double mahalanobis) const;
  void addPrior(MatrixXd& H, VectorXd& b) const;                              // block 0
  void addMeas(MatrixXd& H, VectorXd& b, const Node& n, int i) const;         // all factors on n, block i
  void addMotion(MatrixXd& H, VectorXd& b, const Node& a, const Node& c, int i) const;  // c.F_in, blocks i, i+1
  void build(MatrixXd& H, VectorXd& b) const;
  void solve();
  void marginaliseOldest();

  const TrackerParams* tp_;       // lives in Simulation (heap), read live so GUI edits apply
  std::deque<Node> nodes_;
  // Prior on nodes_.front(): energy 0.5 d'L d - eta'd, with d = x - prior_x_ (linearisation point).
  Vec6 prior_x_ = Vec6::Zero();
  Mat6 prior_L_ = Mat6::Zero();
  Vec6 prior_eta_ = Vec6::Zero();
  double psd_ = 0;   // acceleration-noise PSD = q_accel * dt_tick (set in predict)
};

}  // namespace sfsim
