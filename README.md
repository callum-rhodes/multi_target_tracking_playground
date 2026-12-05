# Multi-Target Tracking Playground

[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/build-CMake-brightgreen.svg)](https://cmake.org/)

A C++20 / Dear ImGui sandbox for learning **multi-sensor, multi-target tracking**, with a focus on comparing **centralised** and **decentralised** fusion architectures on identical data.

Truth, sensors and trackers all live in **3D**; the viewer is a **2D top-down** projection (altitude is shown as icon size and in labels). Everything is driven by small YAML scenario files and tweakable live from the GUI.

> **This is a learning project, not production code. Watch a video demonstration by clicking below**

<p align="center">
  <a href="https://youtu.be/OkfwXB6NlO8">
    <img src="docs/assets/preview.png" alt="Watch the demo on YouTube" width="500">
  </a>
</p>

---

## Features

**Simulation**
- Targets with a pluggable trajectory model: constant velocity and coordinated turn (turn rate about +z, constant vertical speed). Targets can be born and die at set times.
- Sensors with a full 3D pose (position + quaternion; boresight is +x in the sensor frame), cone field of view, min/max range, scan rate, detection probability, Poisson clutter, constant bias and per-axis Gaussian noise.
- Two measurement types, selected per sensor: `cartesian` (x, y, z in the sensor frame) and `range_az_el` (range, azimuth, elevation).
- Seeded RNG, so a given scenario is exactly reproducible. Switching architecture in the GUI resets with the same seed, so both modes see **identical truth and measurements**.

**Tracking**
- 6-state constant-velocity `[x y z vx vy vz]` tracks with a selectable **estimator** (works in both centralised and decentralised mode):
  - **EKF**: Joseph-form covariance update.
  - **Sliding-window factor graph**: Gauss-Newton over the last N scans, robust kernels (Huber, Cauchy, Geman-McClure, Tukey), marginalisation of the oldest node into a prior.
- Greedy global nearest-neighbour association with chi-squared gating.
- Multiple sensors can update the same track in one scan (a per-track bitmask stops one sensor updating a track twice).
- Track lifecycle: tentative -> confirmed after N hits, deleted after M misses (separate miss limit for tentatives), plus duplicate-track pruning.

**Decentralised fusion**
- One node per sensor, each running its own tracker.
- Simulated comms network: latency, packet drop, broadcast period, link range, and packet buffering.
- **Posterior sharing**: each node broadcasts only its **own-evidence** posterior per confirmed track, in information form `(x, L)`, as origin-keyed entries `(origin node, origin track)`. Receivers keep a last-writer-wins menu of entries, with information decayed as `exp(-age/tau)`.
- **Multi-hop relay**: stored entries are forwarded with a hop limit (`relay_ttl`) and a per-packet cap (`relay_top_k`), so nodes out of direct range still receive each other's tracks. Entries are never sent back to their origin.
- **Priors**: each menu entry becomes a prior. A prior is *claimed* by a local confirmed track when it falls inside a tight gate (`prior_claim_chi2`) and kept inside a looser one (`prior_release_chi2`). A track holds at most one prior per origin node.
- **Fused view** (replaces covariance intersection): a track's own estimate plus its claimed priors. With the EKF this is an information-form sum; with the factor graph the priors are inserted into a copy of the window at their own timestamps. Measurements are gated against the fused view, but the own-only filter is the only thing updated and the only thing broadcast, so shared information is never double counted.
- **Unclaimed priors**: a prior no local track claims is shown as a `Received` track. If this node's own sensor gets `prior_confirm_hits` hits on it, it is promoted to a local confirmed track (seeded from the prior's mean with a vague position sigma, then updated with the stored measurements).

**GUI** (SDL2 + OpenGL3 + Dear ImGui, docking layout)
- Pan / zoom / camera-follow, grid, scale bar, sensor FOV sectors, trails, measurement blips that fade with age, 2-sigma covariance ellipses.
- Live sliders for sensor parameters, tracker parameters, estimator settings, posterior-sharing settings and comms settings.
- Scenario browser (`Ctrl+O`), reload (`Ctrl+R`), pause (`Space`), seed + reset.
- Telemetry table and a rolling per-target position-error plot.
- In decentralised mode: view all nodes, or a single node (showing the posterior it transmits, its fused estimate and the link between them), plus comm-link overlay.
- Factor-graph overlay: window nodes and motion factors, measurement factors (red when robustified) and, in the single-node view, the received priors attached to the fused window.

<!-- ---

## Architecture

The code is split into layers so the maths can run without any rendering.

```mermaid
flowchart LR
  T[Targets<br/>trajectory models] --> S[Sensors<br/>FOV, noise, clutter]
  S -->|Measurements| F{IFusion}
  F --> C[CentralisedTracker]
  F --> D[DecentralisedFusion<br/>nodes + CommNetwork]
  C --> Snap[Snapshot]
  D --> Snap
  Snap --> V[GUI<br/>read-only view]
```

| Layer | Directory | Responsibility |
|---|---|---|
| A. Core + sensors | `src/core`, `src/sensors` | Types, targets, sensors, measurement models |
| B. Tracking | `src/tracking` | EKF, centralised tracker, decentralised fusion, `IFusion` interface |
| C. Simulation | `src/sim` | Clock and execution order, comms network, scenario loading, `Snapshot` |
| D. View | `app/main_gui.cpp`, `src/view` | ImGui front end; reads `Simulation::snapshot()` only |

`sfsim_core` (layers A-C) has no rendering dependencies, so it is usable headless and testable. -->

### Project structure

```text
sensor_fusion_playground/
├── CMakeLists.txt
├── Doxyfile                       # doxygen Doxyfile -> docs/html
├── app/
│   ├── main_gui.cpp               # SDL2 + OpenGL3 + Dear ImGui front end
│   └── main_headless.cpp          # runs a scenario, prints a summary
├── scenarios/                     # YAML scenario files
│   ├── default.yaml               # 3 range/az/el sensors, 4 targets, decentralised
│   ├── cartesian_clutter.yaml     # Cartesian sensor pair, heavy clutter
│   └── corridor.yaml              # line of short-range sensors, 2 targets
├── src/
│   ├── core/                      # Types, Target + trajectory models, maths helpers, RateCounter
│   ├── sensors/                   # Sensor, Measurement, MeasurementModel
│   ├── tracking/                  # EKF, FactorGraphEstimator, Estimator, InfoForm, CentralisedTracker, Decentralised, IFusion, TrackerParams
│   ├── sim/                       # Simulation, Scenario(+Loader), CommNetwork, Snapshot
│   └── view/                      # Viewport (world <-> screen)
└── test/                          # measurement-model tests (written against an older API; not built by CMake)
```

---

## Getting started

### Prerequisites

- A C++20 compiler (GCC 10+, Clang 11+, MSVC 2019+) and CMake 3.16+
- **SDL2** and **OpenGL** development packages (only needed for the GUI)
  - Ubuntu/Debian: `sudo apt install libsdl2-dev`
  - macOS: `brew install sdl2`
- Eigen, yaml-cpp and Dear ImGui (`docking` branch) are used from the system if found; otherwise CMake downloads them automatically (this needs network access on the first configure).

### Build

```bash
git clone <your-repo-url>
cd sensor_fusion_playground
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

Headless only (no SDL2/ImGui needed):

```bash
cmake -S . -B build -DSFSIM_GUI=OFF
```

### Run

```bash
./build/sfsim_gui                          # loads scenarios/default.yaml
./build/sfsim_gui scenarios/corridor.yaml  # or pick a scenario
./build/sfsim_headless [scenario.yaml]     # 30 s of sim time, summary every 50 steps
```

### Controls

| Input | Action |
|---|---|
| Mouse wheel | Zoom about the cursor |
| Left / middle drag | Pan (disabled while following a target) |
| `Space` | Pause / resume |
| `Ctrl+O` / `Ctrl+R` | Open scenario / reload current scenario |

### Reading the display

| Element | Meaning |
|---|---|
| Green filled circle | Ground truth target (size grows with altitude) |
| Coloured cross | Measurement, fading with age (colour = sensor) |
| Amber circle + velocity line | Confirmed track |
| Red circle | Fused track (decentralised): own estimate plus claimed priors |
| Thin green circle `R<node>.<id>` (single-node view only) | `Received` track: a neighbour's posterior that no local track has claimed |
| Grey circle | Tentative track (toggle "tentative") |
| Ellipse | 2-sigma position covariance |
| Dashed lines | Comm links, and fusion links between a fused track and its sources |
| Blue square (single-node view) | The node's own-only track: `TX#node_id` (factor graph: the posterior actually transmitted) or `L#node_id` |
| Cyan chain (factor graph) | Window nodes joined by motion factors; lines to crosses are measurement factors (red = robustified) |
| Green dashed lines `R<node>.<id>` (single-node view, factor graph) | Received priors attached to the fused window, tagged with their origin |

---

## Scenario files

Scenarios are YAML. Unknown keys are rejected with a line number, so a typo such as `p_detct` fails loudly instead of silently using the default. **Angles in the file are in degrees**; the loader converts to radians.

```yaml
name: "My scenario"
sim: {dt: 0.02, seed: 1}
fusion: decentralised            # or: centralised (the GUI checkbox can override)
comms: {enabled: true, latency_s: 0.1, drop_prob: 0.05, period_s: 0.5, range_m: 7500}
tracker: {q_accel: 1.6, gate_chi2: 11.34, confirm_hits: 25}

sensors:   # ids are assigned from list order: S0, S1, ...
  - {type: range_az_el, position: [-3000, -2000, 30], yaw_deg: 34.4,
     fov_half_angle_deg: 54.4, max_range: 7500, update_rate_hz: 5,
     sigma: [1, 0.573, 0.573]}          # [m, deg, deg] for range_az_el

targets:
  - {id: 1, position: [-1500, -500, 0], velocity: [70, 15, 0]}
  - {id: 2, position: [1500, 1500, 0], velocity: [-60, -10, 0],
     trajectory: {type: coordinated_turn, turn_rate_deg_s: 2.292}}
```

| Block | Keys (defaults in brackets) |
|---|---|
| `sim` | `dt` (0.1 s), `seed` (1) |
| `fusion` | `centralised` (default) or `decentralised` |
| `comms` | `enabled` (true), `latency_s` (0.1), `drop_prob` (0.05), `period_s` (0.5), `range_m` (10000) |
| `tracker` | `q_accel` (1.6), `gate_chi2` (11.34), `confirm_hits` (10), `delete_misses` (10), `delete_misses_tentative` (2), `init_vel_sigma` (100), `stale_after_s` (3), `prior_confirm_hits` (5), `prior_reset_misses` (5), plus the posterior-sharing keys below |
| `sensors[]` | `type` and `position` and `sigma` are **required**. Optional: `enabled` (true), `yaw_deg`/`pitch_deg`/`roll_deg` (0), `fov_half_angle_deg` (about 28.6), `min_range` (1), `max_range` (10000), `update_rate_hz` (5), `bias` (0), `p_detect` (0.9), `clutter_rate` (5 per scan) |
| `targets[]` | `id` and `position` required. Optional: `velocity` (0), `birth_time` (0), `death_time` (never), `trajectory` (`constant_velocity`, or `coordinated_turn` with `turn_rate_deg_s`) |

**Posterior-sharing keys** (all under `tracker`, decentralised only):

| Key | Default | Meaning |
|---|---|---|
| `info_decay_tau_s` | 10 | Menu information is scaled by `exp(-age/tau)`, recomputed from the stored entry each tick |
| `relay_ttl` | 1 | Hops an entry may be forwarded (0 = direct neighbours only) |
| `relay_top_k` | 8 | Max relayed entries per packet (own entries are always sent) |
| `prior_claim_chi2` | 10.64 | 6 dof gate to *claim* a prior for a track (90%) |
| `prior_release_chi2` | 22.46 | 6 dof gate to *keep* a claim (99.9%); should be >= the claim gate (hysteresis) |
| `prior_seed_pos_sigma` | 100 | Position sigma (m) when a track is seeded from a prior's mean |

**Estimator settings** are not read from YAML yet: choose the estimator and edit the `fg_*` values from the GUI (Fusion architecture), or in `TrackerParams`:

| Parameter | Default | Meaning |
|---|---|---|
| `estimator` | EKF | `EKF` or sliding-window `FactorGraph` |
| `fg_window` | 10 | Window length in scans |
| `fg_kernel` / `fg_kernel_param` | Huber / 3.0 | Robust kernel and its threshold on the Mahalanobis residual |
| `fg_iterations` | 3 | Max Gauss-Newton iterations per solve |
| `fg_tol` | 1e-4 | Early exit when the largest state increment is below this |
| `fg_relin_threshold` | 0.1 (x6) | A node's cached linearisation is reused until its estimate moves further than this (0 = always relinearise). The GUI sets position and velocity separately |
| `fg_node_snap_s` | 0.1 | Fused view: a prior within this of an existing window node attaches to it, else a new node is created |

`comms.buffer_time_s` (10 s, packets older than this are dropped) is likewise only settable in code.

Conventions: yaw is about +z (0 deg = +x); a positive pitch tips the boresight **down**; a positive turn rate is counter-clockwise seen from above. `sigma` is mandatory because a default of 5 would mean 5 *radians* of azimuth noise on a `range_az_el` sensor.

---

## How it works

### One simulation step

1. Advance every living target with its trajectory model.
2. Each sensor that is due scans: it keeps targets inside its FOV, applies `p_detect`, converts truth to the sensor's measurement space, adds bias and noise, and adds Poisson clutter.
3. The measurements go to the active `IFusion` (centralised or decentralised).
4. A `Snapshot` (truth, measurements, fused/own tracks, own-only tracks) is published for the view.

### Measurement models

Each sensor owns a `MeasurementModel`, which picks a set of function pointers once at construction based on the sensor's `MeasType`. Callers just use `Meas2World`, `World2Meas`, the two Jacobians and `Residual`, and never branch on the measurement type. Adding a new measurement type means writing five functions, adding an enum value and adding one row to the library table in `MeasurementModel.cpp`.

For `range_az_el`, with the target at `(x, y, z)` in the sensor frame:

$$
z = \begin{bmatrix} r \\ \text{az} \\ \text{el} \end{bmatrix} =
\begin{bmatrix} \sqrt{x^2+y^2+z^2} \\ \operatorname{atan2}(y, x) \\ \operatorname{atan2}\left(z, \sqrt{x^2+y^2}\right) \end{bmatrix}
$$

The EKF uses `H = dh/dx`, where the position block is the model's Jacobian rotated into the world frame and the velocity block is zero (no sensor observes velocity). Azimuth residuals are wrapped to `[-pi, pi]`.

### Estimation

Constant-velocity prediction with a continuous white-noise-acceleration (CWNA) process model, where `q` is a noise PSD in m^2/s^5:

$$
F = \begin{bmatrix} I & \Delta t\, I \\ 0 & I \end{bmatrix}, \qquad
Q = q \begin{bmatrix} \tfrac{\Delta t^3}{3} I & \tfrac{\Delta t^2}{2} I \\ \tfrac{\Delta t^2}{2} I & \Delta t\, I \end{bmatrix}
$$

Gating uses the squared Mahalanobis distance of the innovation, `d^2 = y^T S^-1 y` with `S = H P H^T + R`, compared against a chi-squared threshold (3 degrees of freedom; 99% = 11.34).

### Sliding-window factor graph

An alternative estimator behind the same interface as the EKF (`x` and `P` always hold the latest-state estimate). The window holds the last N *scans*, one node per scan, created on the first update of a scan:

- **Motion factors** link consecutive nodes with the same CWNA `F` and `Q` as the EKF (full rank, so the information form exists, which is why the old discrete white-noise model was replaced).
- **Measurement factors** use the sensor's own `MeasurementModel`, robustified by iteratively reweighted least squares: the kernel weight is fixed at each linearisation.
- **Within a scan**, updates are a cheap last-node EKF update (with the measurement noise inflated by the kernel weight) so gating sees new evidence. The full window solve runs once per scan.
- **Solve**: Gauss-Newton on the block-tridiagonal normal equations (LDLT sweep, O(K 6^3)). The last pivot gives `P`, and the Schur complement of the first node is reused to marginalise it when the window slides, leaving a prior on the new front node.
- **Caching**: each node's measurement Hessian is reused until its estimate moves past `fg_relin_threshold`.
- **Own posterior for sharing**: the newest node's state and final pivot `L` (its marginal information).
- **Fused view**: priors received from neighbours are inserted into a *copy* of the window at their own timestamps (snapped to a node within `fg_node_snap_s`, otherwise a new node is created), the copy is solved, and the result is propagated to now. The own-only graph is never modified, so only own evidence is ever shared.

### Centralised tracking

All sensors feed one track pool. A scan is a pipeline of phases, each taking measurements by value and returning the ones it did not claim:

```
beginScan -> associateConfirmed -> associateTentative -> spawnTentatives -> endScan
```

New tracks are initialised from the first measurement, with the position covariance obtained by pushing `R` through the measurement-to-world Jacobian.

### Decentralised tracking

Each sensor is a node with its own `CentralisedTracker` (EKF or factor graph). Nodes exchange **posterior entries** instead of whole tracks. Per tick:

1. Every node predicts (`beginScan`).
2. **Receive**: delivered entries go into a per-node menu, last-writer-wins per `(origin node, origin track)` (newer stamp wins, ties broken by TTL). The merge is idempotent, so duplicates and relay loops are harmless. Entries older than `stale_after_s`, and echoes of the node's own tracks, are dropped.
3. **Priors**: one prior per menu entry, refreshed from the stored entry every tick (information decayed by `exp(-age/tau)`). Claims, hit counters and stored measurements survive a refresh.
4. **Assign**: priors are visited most informative first (`trace(L)`). Each is aged to now and gated against the node's confirmed tracks: tight gate (`prior_claim_chi2`) to claim, loose gate (`prior_release_chi2`) to keep an existing claim. A track takes at most one prior per origin node. Claimed priors are summed into the track's fused view.
5. **Associate confirmed**: measurements are gated against the fused view; only the own-only filter is updated.
6. **Broadcast** every `period_s`: own confirmed posteriors (TTL `relay_ttl`) plus stored entries relayed verbatim (origin and stamp kept, TTL decremented, top `relay_top_k` by information, never back to their origin). The network applies range, latency and drop.
7. **Remaining phases**: measurements left over go to unclaimed priors (a prior is promoted to a local track after `prior_confirm_hits` own-sensor hits; `prior_reset_misses` consecutive misses reset the count but do not delete it), then to tentative tracks, then spawn new tentatives.
8. **Fused view**: own-only confirmed tracks plus their claimed priors. Priors that nobody claims appear as `Received` tracks.

Fusing is a plain information-form sum, which is exact when the fused estimates have independent errors. Each shared posterior contains only its origin node's own measurements, so:

$$
P^{-1} = P_{\text{own}}^{-1} + \sum_i L_i, \qquad
x = P\left(P_{\text{own}}^{-1} x_{\text{own}} + \sum_i L_i x_i\right)
$$

with each prior `(x_i, L_i)` aged to now with the CV model (EKF), or inserted at its own timestamp (factor graph). The one caveat is process noise shared by every node that tracks the same manoeuvring target, which makes the true errors weakly correlated and the fused covariance slightly optimistic. The decay `tau` partly offsets this.

Earlier versions fused tracks with **covariance intersection**, which is consistent for any correlation but never adds information (each node's own-only posterior was already independent), so it was more conservative than needed. It has been removed.

<!-- ---

## Status and known limitations

- Association is **greedy nearest-neighbour**, both for measurement-to-track and track-to-track. It can swap or split tracks when targets are close.
- Track-to-track gating treats the two estimates' errors as independent. That is fine for deciding *whether* to fuse, but not exact.
- One sensor per decentralised node and sensor id must equal its index in the scenario (at most 64 sensors).
- The EKF assumes constant velocity, so manoeuvring targets rely on process noise (`q_accel`) to stay tracked. -->

---

## Documentation

API docs can be generated with Doxygen (call and caller graphs need Graphviz):

```bash
doxygen Doxyfile      # output in docs/html
```

## Profiling

A `Profile` build configuration adds `-O2 -g -pg` for `gprof`:

```bash
cmake -S . -B build-profile -DCMAKE_BUILD_TYPE=Profile
```

## License

Distributed under the MIT License. See [LICENSE](LICENSE) for details.