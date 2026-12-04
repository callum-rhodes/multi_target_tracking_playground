#pragma once
#include <vector>
#include "tracking/Estimator.hpp"
#include "tracking/IFusion.hpp"
#include "tracking/TrackerParams.hpp"

namespace sfsim {

// Fusion centre: all sensors' measurements -> one track pool.
// Association is greedy nearest-neighbour for now; replace with GNN (Hungarian) / MHT.
//
// One scan is processed as a pipeline:
//
//   beginScan -> [ associate / spawn phases, in any order you like ] -> endScan
//
// Every association phase takes the measurements it is offered BY VALUE and returns the ones
// it did not claim, so the output of one phase feeds the next and nothing needs a shared
// "used" flag. The per-track "was I updated this scan?" state lives inside the track pool
// (reset in beginScan, read in endScan). step() (the IFusion entry point) simply runs the
// centralised order: confirmed, tentative, spawn.
class CentralisedTracker : public IFusion {
 public:
  explicit CentralisedTracker(const TrackerParams& p) : params_(p) {}
  CentralisedTracker(TrackerParams&&) = delete;  // would dangle immediately
  void step(double t, TrackerId t_id, const std::vector<Sensor>& sensors, const std::vector<Measurement>& ms) override;
  std::vector<Track> tracks() const override;

  // ---- the phases -------------------------------------------------------------------------
  // Predict every track to time t and decide, ONCE, whether a scan happened. `scanned` must be
  // computed from the original input: later phases may see an empty remainder simply because
  // an earlier phase claimed everything, which is not the same as "no scan".
  void beginScan(double t, TrackerId t_id, bool scanned);

  // Assign each prior to at most one Confirmed track, most informative prior first (track-to-track
  // Mahalanobis gating, tight gate to claim / loose gate to release). One prior per origin node per track.
  // Also caches each track's claimed-prior information, which the measurement gates use.
  void assignPriors(std::vector<trackPrior>& priors);

  // Confirmed tracks as (own-only estimate + claimed priors, information add). Status Fused if any claim.
  std::vector<Track> fusedView(const std::vector<trackPrior>& priors) const;

  // Factor-graph tracks, once per scan: re-solve a copy of the own-only window with the claimed priors
  // inserted at their stamps. EKF tracks need nothing here (fusedView does the information add).
  void refreshFused(const std::vector<trackPrior>& priors);

  // Own-only posteriors (stamp, x, L) of the Confirmed tracks, for the broadcast posterior menu.
  std::vector<PosteriorEntry> ownPosteriors(TrackerId node, int ttl);

  // Greedy NN between the offered measurements and the tracks that are Confirmed right now.
  std::vector<Measurement> associateConfirmed(const std::vector<Sensor>& sensors, std::vector<Measurement> ms);

  // Test the offered measurements against waiting priors (neighbour cues). A candidate that
  // Offer the measurements to UNCLAIMED priors (neighbour cues). Each matched measurement is stored
  // against the prior; after prior_confirm_hits of them it spawns an own-only Confirmed track.
  // Updates the priors' counters / stored measurements in place; does not add or remove priors.
  std::vector<Measurement> associatePriors(const std::vector<Sensor>& sensors, std::vector<Measurement> ms,
                                               std::vector<trackPrior>& priors);

  // Greedy NN against the tracks that are still tentative at the moment this phase starts.
  std::vector<Measurement> associateTentative(const std::vector<Sensor>& sensors, std::vector<Measurement> ms);

  // Final phase: whatever is left starts new tentative tracks. Nothing is returned, so it takes
  // a const reference rather than ownership.
  void spawnTentatives(const std::vector<Sensor>& sensors, const std::vector<Measurement>& ms);

  // Count misses, delete dead tracks, prune duplicates. Does nothing if no scan happened.
  void endScan();

 private:
  struct Internal {
    Track trackInfo;
    Estimator kf;  // EKF or sliding-window factor graph, per TrackerParams::estimator
    uint64_t sensors_used = 0;  // bit k set = sensor k already updated this track in the current scan
    // Claimed priors, aged to the scan time and summed in information form (rebuilt by assignPriors).
    bool has_prior = false;
    Mat6 prior_L = Mat6::Zero();
    Vec6 prior_eta = Vec6::Zero();
    // Factor graph: cached fused solve (valid at ft), refreshed once per scan by refreshFused.
    bool has_fused = false;
    Vec6 fx = Vec6::Zero();
    Mat6 fP = Mat6::Identity();
    double ft = 0;
    FactorGraphEstimator::FusedWindow fwin;   // the fused window as plain data (GUI)
    // Own-only posterior shared with other nodes, valid at tx_t; refreshed once per scan by refreshFused.
    bool has_tx = false;
    double tx_t = 0;
    Vec6 tx_x = Vec6::Zero();
    Mat6 tx_P = Mat6::Identity();
  };

  // Shared greedy-NN loop for the two track-based phases. Eligibility (confirmed vs tentative) is
  // snapshotted at the start so a tentative that gets confirmed mid-phase keeps taking
  // measurements from other sensors in the same scan, as the old single loop did.
  std::vector<Measurement> associate(const std::vector<Sensor>& sensors, std::vector<Measurement> ms, bool confirmed);

  // Squared Mahalanobis gate distance against the track's fused view (own estimate + claimed priors).
  double gate(const Internal& tr, const Measurement& m, const Sensor& s) const;

  // Spawn an OWN-ONLY Confirmed track from a prior that gathered enough own measurements.
  void promote(trackPrior& c, const std::vector<Sensor>& sensors);

  const TrackerParams& params_;
  std::vector<Internal> pool_;
  uint32_t next_id_ = 1;
  double last_t_ = -1;
  TrackerId t_id_ = 0;   // stamped onto tracks this tracker creates
  bool scanned_ = false; // did a scan happen this tick? (set in beginScan)
};

}  // namespace sfsim
