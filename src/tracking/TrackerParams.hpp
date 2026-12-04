#pragma once
#include <Eigen/Dense>
 
namespace sfsim {
 
enum class EstimatorKind { EKF, FactorGraph };
enum class RobustKernel { None, Huber, Cauchy, GemanMcClure, Tukey };
 
// Tunable tracker settings. Owned by Simulation (like the sensor configs) and edited live from the GUI;
// trackers hold a reference and read the current values on every step.
struct TrackerParams {
  double q_accel = 1.6;          // process noise PSD (m^2/s^5, CWNA); 80 per 0.02 s step in the old DWNA units
  double gate_chi2 = 11.34;      // chi-square 99% for 3 dof
  int confirm_hits = 10;        // number of hits to confirm a tentative track
  int delete_misses = 10;     // number of misses to delete a confirmed track
  int delete_misses_tentative = 2;  // number of misses to delete a tentative track 
  double init_vel_sigma = 100.0;
  // Decentralised Params
  double stale_after_s = 3.0;    // forget a peer's packet after this long
  double track_gate_chi2 = 16.81;  // 6 dof, 99%: track-to-track association
  // Posterior menu (information-form sharing)
  double info_decay_tau_s = 10.0;  // posterior menu information is scaled by exp(-age/tau), recomputed from the stored entry
  int relay_ttl = 1;               // hops an entry may be forwarded (0 = direct neighbours only)
  int relay_top_k = 8;             // max relayed entries per packet (own entries are always sent)
  double prior_claim_chi2 = 10.64;     // 6 dof: tight gate to CLAIM a prior for a track
  double prior_release_chi2 = 22.46;   // 6 dof: looser gate to RELEASE a claim (hysteresis)
  double prior_seed_pos_sigma = 100.0; // m: vague position sigma when a track is seeded from a prior's mean
  // Candidates (a neighbour's confirmed track used as a cue for this node's own sensor)
  int prior_confirm_hits = 5;  // consecutive own-sensor hits before a candidate is promoted to a confirmed track
  int prior_reset_misses = 5;  // this many consecutive misses reset the hit counter (the candidate is NOT deleted)
  // Estimator (centralised only; decentralised always uses the EKF)
  EstimatorKind estimator = EstimatorKind::EKF;
  int fg_window = 10;                          // sliding window length, in scans
  RobustKernel fg_kernel = RobustKernel::Huber;
  double fg_kernel_param = 3.0;                // kernel threshold on the Mahalanobis residual
  int fg_iterations = 3;                       // Max Gauss-Newton iterations per window solve (fixed count, early exit on fg_tol)
  double fg_tol = 1e-4;                        // early-exit: max |state increment| over the window (m, m/s)
  // Per-state-component relinearisation threshold (size = state dim). A node's cached measurement
  // linearisation is reused until its estimate moves further than this in any component; 0 = always relinearise.
  Eigen::VectorXd fg_relin_threshold = Eigen::VectorXd::Constant(6, 0.1);
  double fg_node_snap_s = 0.1;                 // fused view: a prior within this of an existing node attaches to it, else a node is created
};
 
}  // namespace sfsim
