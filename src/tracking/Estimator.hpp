#pragma once
#include <variant>
#include "tracking/ExtendedKalmanFilter.hpp"
#include "tracking/InfoForm.hpp"
#include "tracking/FactorGraphEstimator.hpp"

namespace sfsim {

// Value-type wrapper over the two estimators, chosen from TrackerParams::estimator.
class Estimator {
 public:
  Estimator() = default;  // EKF
  explicit Estimator(const TrackerParams& p) {
    if (p.estimator == EstimatorKind::FactorGraph) impl_ = FactorGraphEstimator(p);
  }
  Estimator(const TrackerParams& p, const Vec6& x0, const Mat6& P0) : Estimator(p) { x() = x0; P() = P0; }

  Vec6& x() { return std::visit([](auto& e) -> Vec6& { return e.x; }, impl_); }
  const Vec6& x() const { return std::visit([](const auto& e) -> const Vec6& { return e.x; }, impl_); }
  Mat6& P() { return std::visit([](auto& e) -> Mat6& { return e.P; }, impl_); }
  const Mat6& P() const { return std::visit([](const auto& e) -> const Mat6& { return e.P; }, impl_); }

  void predict(double dt, double q) { std::visit([&](auto& e) { e.predict(dt, q); }, impl_); }
  double gateDistance(const Measurement& m, const Sensor& s) const {
    return std::visit([&](const auto& e) { return e.gateDistance(m, s); }, impl_);
  }
  void update(const Measurement& m, const Sensor& s) { std::visit([&](auto& e) { e.update(m, s); }, impl_); }

  // Own-evidence posterior (t, x, L) for sharing. Factor graph: newest node + final pivot, no inversion.
  // EKF: x, and P inverted once, at `now`.
  void exportPosterior(double now, double& t, Vec6& xo, Mat6& Lo) {
    if (auto* g = std::get_if<FactorGraphEstimator>(&impl_))
      if (g->exportPosterior(t, xo, Lo)) return;
    t = now;
    xo = x();
    Lo = info::invSym(P());
  }

  const FactorGraphEstimator* graph() const { return std::get_if<FactorGraphEstimator>(&impl_); }

 private:
  std::variant<EKF, FactorGraphEstimator> impl_;
};

}  // namespace sfsim
