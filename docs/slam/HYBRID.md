# unicorn-slam v2: one algorithm from Cartographer + slam_toolbox — plan

Status: plan (2026-11-11). Supersedes the goal of PLAN.md. The goal is not a Rust rewrite of
Cartographer: it is one new 2D lidar SLAM + localization that takes the best of Cartographer and
slam_toolbox for this car, implemented in Rust. The faithful port (phases 0–7, parity-tested)
stays as the **Cartographer reference** inside the bench; the new algorithm is built on its
measured parts, not on a copy of either system.

## 1. Strengths and weaknesses (what each one is actually good at)

| Topic | Cartographer 2D | slam_toolbox (Karto) | Take for v2 |
|---|---|---|---|
| Local map | probability-grid submaps, scan-to-submap match: robust at speed | scan-to-scan/chain match on a running buffer: less robust at speed, throttled to ~2 Hz by default | Cartographer submaps |
| Motion prior | IMU + pose-differencing extrapolator, per-point unwarping; odometry weak, rotation prior anchored at the CSM result | odometry only, no IMU, no unwarping | Cartographer extrapolator **plus** odometry and gyro as measured-σ priors (already measured: 7.69 → 0.55 m) |
| Scan-match uncertainty | none exported; Ceres cost only | explicit covariance from the correlative response | slam_toolbox idea: covariance from the match response, combined with degeneracy (along-track) growth |
| Loop closure search | branch and bound on precomputed grids: fast, exact | correlative search on scan chains near the pose | Cartographer branch and bound |
| Graph | SPA over submaps/nodes, grows without bound in mapping | SPA, with node removal and lifelong updates | SPA with slam_toolbox-style node removal |
| Map persistence | `.pbstream`, frozen in localization; no editing | serialize + **continue mapping**, merge maps, interactive edit | slam_toolbox: continue/extend a saved map, merge sessions |
| Localization | pure localization on frozen map + trimmed live submaps; heavy, no covariance; global search disabled on self-similar tracks | localization on the saved graph with a **rolling buffer** of recent scans (elastic, local) | rolling-buffer localization against the frozen map + branch-and-bound relocalization with an ambiguity check (Cartographer search, our gate) |
| Map change over time | none (frozen) | lifelong: new scans can replace stale parts | lifelong as an opt-in mode (track side objects move between sessions) |
| Tuning surface | ~100 options; the stack sets ~25 | ~70 parameters | ≤ 3 knobs; everything else measured or derived (PARAMS.md) |

## 2. The v2 algorithm (one pipeline)

1. **Front end**: Cartographer-style submaps and scan-to-submap matching, extrapolator with IMU,
   wheel odometry (scale estimated from the map) and per-point unwarping.
2. **Uncertainty**: covariance from the correlative score surface (Karto idea, own derivation) plus
   the along-track growth model already validated by NEES; published on `/tracked_pose/cov`.
3. **Degeneracy-aware fusion**: where the scan does not observe a direction, that direction comes
   from odometry/gyro by information weight, never from the scan's flat cost.
4. **Back end**: SPA pose graph, branch-and-bound loop closure, robust loss, node removal so the
   graph stays bounded (slam_toolbox).
5. **Maps**: one serialized format that supports continue-mapping and merging sessions; import
   Cartographer `.pbstream` and ROS `.pgm/.yaml`.
6. **Localization**: rolling buffer of recent scans matched against the frozen map (elastic, low
   latency), relocalization by branch and bound with the ambiguity gate.

Each step is an A/B against the Cartographer reference (our parity port) and slam_toolbox, kept
only if it beats noise; the order above is also the build order.

## 3. Evaluation (simulation alone cannot judge SLAM)

Simulation is used only for closed-loop safety with the driver and for regression. Accuracy claims
come from real data:
1. **Real car, already on disk**: `stack_master/maps/f/f.pbstream` — check whether it carries the
   per-node range data (Cartographer serializes the filtered point cloud of each trajectory node).
   If it does, it is real-car scans of this track with a reference trajectory (Cartographer's
   optimized nodes, 1053 loop closures): replay them through v2 and measure consistency against it.
2. **Public real logs with reference relations** (Kümmerle et al. 2009): intel, fr079, aces,
   mit-csail, mit-killian, with one odometry stream; and Cartographer's 2D backpack bag.
3. **Real-car rosbags** from the user, when available (reader already exists).
Metrics on real data: relation error (translation/rotation), loop-closure consistency, map
crispness (wall thickness), relocalization success, latency.
