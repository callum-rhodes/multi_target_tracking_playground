#pragma once
#include <deque>
#include <map>
#include <random>
#include <vector>
#include "tracking/IFusion.hpp"
#include <unordered_map>
#include "tracking/CentralisedTracker.hpp"
#include "sim/CommNetwork.hpp"

namespace sfsim {

// Fuse two estimates with unknown cross-correlation. omega picked by minimising trace(P).
void covarianceIntersection(const Vec6& xa, const Mat6& Pa, const Vec6& xb, const Mat6& Pb,
                            Vec6& x, Mat6& P);

struct DecentralisedParams {
  double track_gate_chi2 = 16.81;  // 6 dof, 99%: track-to-track association
  double stale_after_s   = 3.0;    // forget a peer's packet after this long
};

class DecentralisedFusion : public IFusion {
 public:
  DecentralisedFusion(const TrackerParams& tp, size_t n_nodes, CommNetwork& net);
  void step(double t, TrackerId t_id, const std::vector<Sensor>& sensors,
            const std::vector<Measurement>& ms) override;
  std::vector<Track> tracks() const override;
  std::vector<Track> preFusionTracks() const override;

 private:
  struct Node { //TODO: Add the ability to have multiple sensors per node
    TrackerId id;
    std::vector<SensorId> sensorIds;  // which sensors belong to this node
    CentralisedTracker local;
    std::map<TrackKey, PosteriorEntry> sharedPosteriors;           // LWW register per (origin node, origin track id)
    std::vector<Track> fused;                     // this node's view of the world
    std::vector<trackPrior> priors;            // neighbours' confirmed tracks waiting for this node's own evidence
    double next_tx = 0;
  };
  std::vector<Track> TrackFusion(const Node& n, double t) const;

  // Refresh priors from the newest packets, drop stale / redundant ones, and create new
  // ones from remote tracks that nothing this node already holds explains.
  void updatePriors(Node& n, double t) const;

  const TrackerParams& tp_;
  CommNetwork& net_;
  std::vector<Node> nodes_;
  double t_ = 0;   // time of the last step(), used to age unclaimed priors for output
};

}  // namespace sfsim
