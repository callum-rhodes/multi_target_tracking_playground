#pragma once
#include <vector>
#include <array>
#include <utility>
#include "sensors/Measurement.hpp"
#include "sensors/Sensor.hpp"

namespace sfsim {
enum class TrackStatus { Unconfirmed, Confirmed, Fused, Received };   // Received: a neighbour's posterior no local track claims

// Tracks are only unique per node, so anything that holds tracks from several nodes keys by (node, id).
using TrackKey = uint64_t;
constexpr TrackKey trackKey(TrackerId node, uint32_t id) {
  return (TrackKey{node} << 32) | id;
}

struct TrackFusionRef {            // identifies one track in the system
  TrackerId t_id = 0;   // which node fused from
  uint32_t id = 0;      // that node's local track id
};

// One shared own-evidence posterior. L = P^-1, stored as its upper triangle (21 numbers).
struct PosteriorEntry {
  TrackFusionRef origin;
  double stamp = 0;
  Vec6 x = Vec6::Zero();
  std::array<double, 21> L{};
  int ttl = 0;                    // hops this entry may still be forwarded
};
inline std::array<double, 21> packSym(const Mat6& L) {
  std::array<double, 21> a{};
  int k = 0;
  for (int i = 0; i < 6; ++i) for (int j = i; j < 6; ++j) a[k++] = L(i, j);
  return a;
}
inline Mat6 unpackSym(const std::array<double, 21>& a) {
  Mat6 L;
  int k = 0;
  for (int i = 0; i < 6; ++i) for (int j = i; j < 6; ++j) L(i, j) = L(j, i) = a[k++];
  return L;
}

struct windowMeas{
  uint32_t node_id = 0;  // which node's window this measurement came from
  Vec3 worldPos;         // the measurement in world coordinates (for the GUI)
  bool robust = false;    // whether the factor has been robustified
};

struct windowPrior {
  uint32_t node_id = 0;  // window node the prior is attached to
  Vec3 pos = Vec3::Zero();  // the prior's mean position (for the GUI)
  uint32_t origin_node = 0, origin_id = 0;  // which neighbour track the prior came from (for the GUI tag)
};

struct Track {
  uint32_t tracker_id = 0; // TrackerId of the tracker that created this track (for decentralised fusion)
  uint32_t id = 0;
  Vec6 x = Vec6::Zero();
  Mat6 P = Mat6::Identity();
  int hits = 0, misses = 0;
  TrackStatus status = TrackStatus::Unconfirmed;
  std::vector<TrackFusionRef> fused_from;  // which tracks were fused to make this one
  // Factor-graph estimator only (empty otherwise), for the GUI overlay:
  std::vector<Vec3> window_pos;                         // node positions, oldest first
  std::vector<windowMeas> window_meas;   // (node index, measurement in world frame)
  // Posterior shared with other nodes (own-only), valid at tx_t. Own-only tracks only; for the GUI overlay.
  bool has_tx = false;
  double tx_t = 0;
  Vec6 tx_x = Vec6::Zero();
  Mat6 tx_P = Mat6::Identity();
  // Fused factor-graph window (priors inserted at their stamps). Fused-view tracks only; for the GUI overlay.
  std::vector<Vec3> fused_pos;
  std::vector<windowMeas> fused_meas;
  std::vector<windowPrior> fused_priors;
};

// Track information for a prior track that is not locally fused but may inform the local tracker for new spawn candidates.
struct trackPrior {
  TrackFusionRef source;       // (neighbour node, neighbour's local track id): the cue's identity
  Vec6 x = Vec6::Zero();       // prior state estimate ...
  Mat6 P = Mat6::Identity();   // ... and covariance, both valid at `stamp`
  Mat6 L = Mat6::Identity();   // information (decayed), P = L^-1
  double stamp = 0;            // time of the prior estimate generation; also the freshness clock
  int hits = 0;                // own-sensor hits (consecutive: see prior_reset_misses)
  int misses = 0;              // consecutive scans without a hit
  uint32_t claimed_by = 0;     // local track id whose fused view includes this prior (0 = unclaimed)
  std::vector<Measurement> stored;  // own measurements gathered while unclaimed (replayed on spawn)
};

// The seam between layers B and C. centralised and decentralised
// architectures both implement this, so the sim loop and GUI never care which is active.
class IFusion {
 public:
  virtual ~IFusion() = default;
  // `measurements` = everything delivered this tick (already noise-corrupted).
  virtual void step(double t, TrackerId t_id, const std::vector<Sensor>& sensors, const std::vector<Measurement>& measurements) = 0;
  virtual std::vector<Track> tracks() const = 0;

  // Confirmed tracks as each node holds them BEFORE track-to-track fusion.
  virtual std::vector<Track> preFusionTracks() const { return {}; }
};

}  // namespace sfsim
