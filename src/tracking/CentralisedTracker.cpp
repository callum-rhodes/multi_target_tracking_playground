#include "tracking/CentralisedTracker.hpp"

#include <algorithm>
#include "tracking/InfoForm.hpp"
#include <limits>

namespace sfsim {

namespace { // Private helpers

// Bit k set = sensor k. Assumes sensor ids are small integers (< 64); the scenario loader enforces this.
uint64_t sensorBit(const Measurement& m) { return uint64_t{1} << static_cast<unsigned>(m.sensor); }

// Move every measurement that was NOT claimed into a new vector: the "remainder" a phase returns.
std::vector<Measurement> unclaimed(std::vector<Measurement>& ms, const std::vector<char>& used) {
  std::vector<Measurement> ms_remain;
  ms_remain.reserve(ms.size());
  for (size_t j = 0; j < ms.size(); ++j)
    if (!used[j]) ms_remain.push_back(std::move(ms[j]));
  return ms_remain;
}

} // namespace

// ------------------------------------------------------------------ centralised entry point
void CentralisedTracker::step(double t, TrackerId t_id, const std::vector<Sensor>& sensors,
                              const std::vector<Measurement>& ms) {
  bool anyScanned = std::any_of(sensors.begin(), sensors.end(), [&](const Sensor& s) { return s.scannedAt(t); });
  beginScan(t, t_id, anyScanned);
  auto ms_remain = associateConfirmed(sensors, ms);             // copies ms into the by-value parameter
  ms_remain = associateTentative(sensors, std::move(ms_remain));
  spawnTentatives(sensors, ms_remain);
  endScan();
}

// ------------------------------------------------------------------ phases
void CentralisedTracker::beginScan(double t, TrackerId t_id, bool scanned) {
  const double dt = (last_t_ < 0) ? 0.0 : t - last_t_;
  last_t_ = t;
  t_id_ = t_id;
  scanned_ = scanned;
  for (auto& tr : pool_) {
    if (dt > 0) tr.kf.predict(dt, params_.q_accel);
    tr.sensors_used = 0;  // nobody has been updated yet in this scan
  }
}

// Associate confirmed calls associate with the confirmed bool true
std::vector<Measurement> CentralisedTracker::associateConfirmed(const std::vector<Sensor>& sensors,
                                                                std::vector<Measurement> ms) {
  return associate(sensors, std::move(ms), true);
}

// Associate tentative calls associate with the confirmed bool false
std::vector<Measurement> CentralisedTracker::associateTentative(const std::vector<Sensor>& sensors,
                                                                std::vector<Measurement> ms) {
  return associate(sensors, std::move(ms), false);
}

// Shared associate function for confirmed and tentative tracks.
std::vector<Measurement> CentralisedTracker::associate(const std::vector<Sensor>& sensors,
                                                       std::vector<Measurement> ms, bool confirmed) {
  // No scan this tick: coast only. Misses are counted per scan, not per tick.
  if (!scanned_ || ms.empty()) return ms;

  // Uses confirmed bool to determine if we should be associating against confirmed or tentative tracks.
  std::vector<char> eligible(pool_.size(), 0);
  for (size_t i = 0; i < pool_.size(); ++i)
    eligible[i] = (pool_[i].trackInfo.status == TrackStatus::Confirmed) == confirmed;
  std::vector<char> used(ms.size(), 0);

  // Greedy NN: repeatedly take the globally smallest gated pair. Distances are recomputed every
  // round because a track's covariance changes as soon as it is updated.
  while (true) {
    double best = std::numeric_limits<double>::max();
    size_t bi = 0, bj = 0;
    for (size_t i = 0; i < pool_.size(); ++i) {
      if (!eligible[i]) continue;
      for (size_t j = 0; j < ms.size(); ++j) {
        if (used[j]) continue;
        if (pool_[i].sensors_used & sensorBit(ms[j])) continue;  // track already has this sensor's measurement
        const Sensor& s = sensors.at(ms[j].sensor);
        const double d = gate(pool_[i], ms[j], s);
        if (d < params_.gate_chi2 && d < best) { best = d; bi = i; bj = j; }
      }
    }
    if (best == std::numeric_limits<double>::max()) break;

    Internal& tr = pool_[bi];
    tr.kf.update(ms[bj], sensors.at(ms[bj].sensor));
    if (tr.sensors_used == 0) {  // first update this scan: count the hit once
      ++tr.trackInfo.hits;
      tr.trackInfo.misses = 0;
      if (tr.trackInfo.hits >= params_.confirm_hits) tr.trackInfo.status = TrackStatus::Confirmed;
    }
    tr.sensors_used |= sensorBit(ms[bj]);
    used[bj] = 1;
  }
  return unclaimed(ms, used);
}

// Gate against the fused view (own estimate + claimed priors) when the track has claims.
double CentralisedTracker::gate(const Internal& tr, const Measurement& m, const Sensor& s) const {
  if (tr.has_fused) {   // factor graph: the cached fused solve, propagated to now
    EKF e;
    e.x = tr.fx;
    e.P = tr.fP;
    e.predict(std::max(0.0, last_t_ - tr.ft), params_.q_accel);
    return e.gateDistance(m, s);
  }
  if (!tr.has_prior) return tr.kf.gateDistance(m, s);
  EKF e;
  e.x = tr.kf.x();
  e.P = tr.kf.P();
  info::addInfo(e.x, e.P, tr.prior_L, tr.prior_eta);
  return e.gateDistance(m, s);
}

void CentralisedTracker::assignPriors(std::vector<trackPrior>& priors) {
  for (auto& tr : pool_) {
    tr.has_prior = false;
    tr.prior_L.setZero();
    tr.prior_eta.setZero();
  }

  std::vector<size_t> order(priors.size());
  for (size_t k = 0; k < order.size(); ++k) order[k] = k;
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return priors[a].L.trace() > priors[b].L.trace(); });

  std::vector<std::vector<TrackerId>> origins(pool_.size());   // origin nodes already claimed, per track
  auto taken = [&](size_t i, TrackerId node) {
    return std::find(origins[i].begin(), origins[i].end(), node) != origins[i].end();
  };

  for (size_t k : order) {
    trackPrior& p = priors[k];
    // The prior aged to now: for gating and the fused view only, never stored back.
    Vec6 xa = p.x;
    Mat6 La = p.L;
    info::age(xa, La, last_t_ - p.stamp, params_.q_accel);
    const Mat6 Pa = info::invSym(La);
    auto dist = [&](size_t i) {
      const Vec6 d = pool_[i].kf.x() - xa;
      return d.dot((pool_[i].kf.P() + Pa).ldlt().solve(d));
    };

    int owner = -1;   // current owner, if it still exists and is confirmed
    if (p.claimed_by != 0)
      for (size_t i = 0; i < pool_.size(); ++i)
        if (pool_[i].trackInfo.id == p.claimed_by && pool_[i].trackInfo.status == TrackStatus::Confirmed) {
          owner = static_cast<int>(i);
          break;
        }

    int pick = -1;
    if (owner >= 0 && !taken(owner, p.source.t_id) && dist(owner) < params_.prior_release_chi2) {
      pick = owner;                                  // keep the claim (loose gate)
    } else {
      double best = params_.prior_claim_chi2;        // new claim (tight gate)
      for (size_t i = 0; i < pool_.size(); ++i) {
        if (pool_[i].trackInfo.status != TrackStatus::Confirmed || taken(i, p.source.t_id)) continue;
        const double d = dist(i);
        if (d < best) { best = d; pick = static_cast<int>(i); }
      }
    }

    if (pick < 0) { p.claimed_by = 0; continue; }
    Internal& tr = pool_[pick];
    if (p.claimed_by != tr.trackInfo.id) { p.hits = 0; p.misses = 0; p.stored.clear(); }
    p.claimed_by = tr.trackInfo.id;
    origins[pick].push_back(p.source.t_id);
    tr.has_prior = true;
    tr.prior_L += La;
    tr.prior_eta += La * xa;
  }
}

std::vector<Track> CentralisedTracker::fusedView(const std::vector<trackPrior>& priors) const {
  std::vector<Track> out;
  for (const auto& tr : pool_) {
    if (tr.trackInfo.status != TrackStatus::Confirmed) continue;
    Track t = tr.trackInfo;
    t.x = tr.kf.x();
    t.P = tr.kf.P();
    Mat6 Ls = Mat6::Zero();
    Vec6 es = Vec6::Zero();
    for (const auto& p : priors) {
      if (p.claimed_by != t.id) continue;
      Vec6 xa = p.x;
      Mat6 La = p.L;
      info::age(xa, La, last_t_ - p.stamp, params_.q_accel);
      Ls += La;
      es += La * xa;
      t.fused_from.push_back(p.source);
    }
    if (tr.kf.graph()) {   // factor graph: the cached fused solve (see refreshFused), propagated to now
      if (!tr.has_fused) {
        t.fused_from.clear();
      } else {
        EKF e;
        e.x = tr.fx;
        e.P = tr.fP;
        e.predict(std::max(0.0, last_t_ - tr.ft), params_.q_accel);
        t.x = e.x;
        t.P = e.P;
        t.status = TrackStatus::Fused;
      }
      for (const Vec3& w : tr.fwin.node_pos) t.fused_pos.push_back(w);
      for (const auto& m : tr.fwin.meas) t.fused_meas.push_back({m.node, m.world, m.robust});
      for (const auto& p : tr.fwin.priors) t.fused_priors.push_back({p.node, p.pos, p.origin_node, p.origin_id});
      out.push_back(std::move(t));
      continue;
    }
    if (!t.fused_from.empty()) {
      info::addInfo(t.x, t.P, Ls, es);
      t.status = TrackStatus::Fused;
    }
    out.push_back(std::move(t));
  }
  return out;
}

// Factor-graph tracks: once per scan, solve a COPY of the own-only window with the claimed priors
// inserted at their stamps. The own-only graph is never touched, so it only ever marginalises own evidence.
void CentralisedTracker::refreshFused(const std::vector<trackPrior>& priors) {
  if (!scanned_) return;   // between scans the cached solve is just propagated (gate / fusedView)
  for (auto& tr : pool_) {
    tr.has_fused = false;
    tr.has_tx = false;
    if (tr.trackInfo.status != TrackStatus::Confirmed) continue;
    const FactorGraphEstimator* g = tr.kf.graph();
    if (!g) {   // EKF: the shared posterior is just the current estimate
      tr.tx_t = last_t_;
      tr.tx_x = tr.kf.x();
      tr.tx_P = tr.kf.P();
      tr.has_tx = true;
      continue;
    }
    Mat6 L;
    tr.kf.exportPosterior(last_t_, tr.tx_t, tr.tx_x, L);   // newest own node + final pivot
    tr.tx_P = info::invSym(L);
    tr.has_tx = true;
    std::vector<FactorGraphEstimator::PriorFactor> pf;
    for (const auto& p : priors)
      if (p.claimed_by == tr.trackInfo.id) pf.push_back({p.stamp, p.x, p.L, p.source.t_id, p.source.id});
    FactorGraphEstimator::FusedWindow win;
    tr.has_fused = !pf.empty() && g->fuse(pf, last_t_, tr.fx, tr.fP, &win);
    tr.fwin = tr.has_fused ? std::move(win) : g->snapshotWindow();
    tr.ft = last_t_;
  }
}

std::vector<PosteriorEntry> CentralisedTracker::ownPosteriors(TrackerId node, int ttl) {
  std::vector<PosteriorEntry> out;
  for (auto& tr : pool_) {
    if (tr.trackInfo.status != TrackStatus::Confirmed) continue;
    double t = last_t_;
    Vec6 x;
    Mat6 L;
    tr.kf.exportPosterior(last_t_, t, x, L);
    PosteriorEntry e;
    e.origin = {node, tr.trackInfo.id};
    e.stamp = t;
    e.x = x;
    e.L = packSym(L);
    e.ttl = ttl;
    out.push_back(e);
  }
  return out;
}

std::vector<Measurement> CentralisedTracker::associatePriors(const std::vector<Sensor>& sensors,
                                                                 std::vector<Measurement> ms,
                                                                 std::vector<trackPrior>& priors) {
  if (!scanned_) return ms;

  // Age each candidate from the time its estimate was valid to now. Done from the stored
  // estimate every tick (not cumulatively), so there is no covariance drift between packets.
  std::vector<EKF> aged(priors.size());
  for (size_t c = 0; c < priors.size(); ++c) {
    aged[c].x = priors[c].x;
    aged[c].P = priors[c].P;
    aged[c].predict(std::max(0.0, last_t_ - priors[c].stamp), params_.q_accel);
  }

  // Priors are never updated by measurements, so pair distances cannot change once computed.
  // That lets us sort all gated pairs once and accept in order (greedy NN) instead of re-scanning.
  struct Pair { double d; size_t c, m; };
  std::vector<Pair> pairs;
  for (size_t c = 0; c < priors.size(); ++c) {
    if (priors[c].claimed_by != 0) continue;  // claimed: informs a track's fused view instead
    for (size_t m = 0; m < ms.size(); ++m) {
      const double d = aged[c].gateDistance(ms[m], sensors.at(ms[m].sensor));
      if (d < params_.gate_chi2) pairs.push_back({d, c, m});
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d < b.d; });

  // A prior claims at most one measurement per scan, and a measurement serves one prior.
  std::vector<char> used(ms.size(), 0), hit(priors.size(), 0);
  for (const Pair& pr : pairs) {
    if (used[pr.m] || hit[pr.c]) continue;
    used[pr.m] = hit[pr.c] = 1;
    trackPrior& c = priors[pr.c];
    ++c.hits;
    c.misses = 0;
    c.stored.push_back(ms[pr.m]);
    if (c.hits >= params_.prior_confirm_hits) promote(c, sensors);
  }

  // Misses: enough in a row wipe the hit counter, but the candidate itself survives. Only the
  // neighbour's track going stale (handled by the fusion layer) removes it.
  for (size_t c = 0; c < priors.size(); ++c) {
    if (priors[c].claimed_by != 0 || hit[c]) continue;
    if (++priors[c].misses >= params_.prior_reset_misses) {
      priors[c].hits = 0;
      priors[c].stored.clear();
      priors[c].misses = 0;
    }
  }
  return unclaimed(ms, used);
}

// The new track is OWN-ONLY: the prior's mean seeds the state (propagated to the first stored
// measurement) with a vague covariance, then the stored measurements are replayed. The prior's
// information is not in this track; the prior stays in the posterior menu and enters only the fused view.
void CentralisedTracker::promote(trackPrior& c, const std::vector<Sensor>& sensors) {
  Internal n;
  n.kf = Estimator(params_);
  const double t0 = c.stored.front().time;
  n.kf.x() = c.x;
  n.kf.x().head<3>() += c.x.tail<3>() * (t0 - c.stamp);   // mean only (dt may be negative)
  n.kf.P().setZero();
  n.kf.P().topLeftCorner<3, 3>() = Mat3::Identity() * params_.prior_seed_pos_sigma * params_.prior_seed_pos_sigma;
  n.kf.P().bottomRightCorner<3, 3>() = Mat3::Identity() * params_.init_vel_sigma * params_.init_vel_sigma;
  double tk = t0;
  for (const Measurement& m : c.stored) {
    if (m.time > tk) { n.kf.predict(m.time - tk, params_.q_accel); tk = m.time; }
    n.kf.update(m, sensors.at(m.sensor));
  }
  if (last_t_ > tk) n.kf.predict(last_t_ - tk, params_.q_accel);
  n.trackInfo.id = next_id_++;
  n.trackInfo.tracker_id = t_id_;
  n.trackInfo.hits = static_cast<int>(c.stored.size());   // genuine own-sensor evidence
  n.trackInfo.misses = 0;
  n.trackInfo.status = TrackStatus::Confirmed;
  n.sensors_used = sensorBit(c.stored.back());            // updated this scan, so endScan won't count a miss
  c.claimed_by = n.trackInfo.id;
  c.hits = 0;
  c.misses = 0;
  c.stored.clear();
  pool_.push_back(std::move(n));
}

void CentralisedTracker::spawnTentatives(const std::vector<Sensor>& sensors, const std::vector<Measurement>& ms) {
  const size_t pre_existing = pool_.size();
  for (size_t j = 0; j < ms.size(); ++j) {
    // Several sensors often see the same target on one tick: don't spawn twins
    bool twin = false;
    const Sensor& s = sensors.at(ms[j].sensor);
    for (size_t i = pre_existing; i < pool_.size(); ++i)
      if (pool_[i].kf.gateDistance(ms[j], s) < params_.gate_chi2) { twin = true; break; }
    if (twin) continue;

    Internal n;
    n.kf = Estimator(params_);
    n.trackInfo.id = next_id_++;
    n.trackInfo.tracker_id = t_id_;
    n.kf.P().setZero();

    // Initialize the new track's state and covariance
    const Vec3 z_world = s.model().Meas2World(ms[j].pose.position, ms[j].pose.orientation, ms[j].z);
    n.kf.x().head<3>() = z_world;

    const Mat3 J = s.model().Meas2WorldJacobian(ms[j].pose.position, ms[j].pose.orientation, ms[j].z);
    n.kf.P().topLeftCorner<3, 3>() = J * ms[j].R * J.transpose();
    n.kf.P().bottomRightCorner<3, 3>() = Mat3::Identity() * params_.init_vel_sigma * params_.init_vel_sigma;

    n.trackInfo.hits = 1;
    n.sensors_used = sensorBit(ms[j]);  // born from this scan: not a miss
    pool_.push_back(std::move(n));
  }
}

void CentralisedTracker::endScan() {
  if (!scanned_) return;  // coast-only tick: no evidence either way

  // A track that no phase updated this scan has missed.
  for (auto& tr : pool_)
    if (tr.sensors_used == 0) ++tr.trackInfo.misses;

  std::erase_if(pool_, [&](const Internal& tr) {
    return tr.trackInfo.status == TrackStatus::Confirmed
        ? tr.trackInfo.misses >= params_.delete_misses
        : tr.trackInfo.misses >= params_.delete_misses_tentative;
  });

  // Duplicate pruning: two tracks at (nearly) the same place with the same velocity are one target
  std::vector<char> drop(pool_.size(), 0);
  for (size_t i = 0; i < pool_.size(); ++i)
    for (size_t k = i + 1; k < pool_.size(); ++k) {
      if (drop[i] || drop[k]) continue;
      const bool close = (pool_[i].kf.x().head<3>() - pool_[k].kf.x().head<3>()).norm() < 40.0 &&
                         (pool_[i].kf.x().tail<3>() - pool_[k].kf.x().tail<3>()).norm() < 25.0;
      if (!close) continue;
      (pool_[i].trackInfo.hits >= pool_[k].trackInfo.hits ? drop[k] : drop[i]) = 1;
    }
  size_t w = 0;
  for (size_t i = 0; i < pool_.size(); ++i)
    if (!drop[i]) {
      if (w != i) pool_[w] = std::move(pool_[i]);
      ++w;
    }
  pool_.resize(w);
}

std::vector<Track> CentralisedTracker::tracks() const {
  std::vector<Track> out;
  for (const auto& tr : pool_) {
    Track t = tr.trackInfo; t.x = tr.kf.x(); t.P = tr.kf.P();
    if (tr.has_tx) { t.has_tx = true; t.tx_t = tr.tx_t; t.tx_x = tr.tx_x; t.tx_P = tr.tx_P; }
    if (const auto* g = tr.kf.graph()) {
      uint32_t k = 0;
      for (const auto& node : g->window()) {
        t.window_pos.push_back(node.x.head<3>());
        for (const auto& f : node.meas) {
          auto wm = windowMeas{.node_id = k, .worldPos = f.world, .robust = f.robust};
          t.window_meas.push_back(wm);
        }
        ++k;
      }
    }
    out.push_back(t);
  }
  return out;
}

}  // namespace sfsim
