# unicorn-slam: 2D lidar SLAM and localization in Rust — plan

Status: plan (2026-11-10). Owner: the `slam-rs` teammate, coordinated by the lead.
This reopens the earlier decision to keep Cartographer in C++ (user request, 2026-11-10).

## 0. Goal and constraints

Replace Cartographer, which the stack uses for mapping (`mapping_2d.lua`) and pure localization
(`localization_2d.lua`, frozen `.pbstream`), with a Rust crate that:
- builds a map of a race track from `/scan` (+ optional IMU and wheel odometry);
- localizes on a frozen map at racing speed with low latency;
- is judged by measured comparison against Cartographer C++ (and slam_toolbox), not assumptions;
- serves the real-car goal: every parameter is a measured sensor property, a fixed constant with
  its rationale, or one of very few knobs (as for `unicorn-next`).

Constraints:
- `unicorn-racing-stack/` and `creating_autonomous_car/` stay unmodified (read only).
- **Licensing.** Cartographer is Apache-2.0: porting its algorithms and structure is allowed;
  ported files keep an attribution header and the crate is licensed `Apache-2.0` (the workspace
  is MIT, which can depend on it). slam_toolbox and open_karto are **LGPL-2.1**: read for design
  ideas only, never translate their code; implement those ideas from the papers
  (Olson 2009 correlative scan matching, Konolige 2010 SPA). Downloaded sources go in their own
  directory outside the repo and are treated as untrusted (read only, never built or run on the host).
- No other session's processes, containers or images are touched (the `lio-ros1:*`, `carto-*`
  images and that session's folder belong to another session's SLAM benchmark). Baselines run in our
  own image.
- Not a git repo; nothing is committed.

## 1. What Cartographer 2D does (the parts the stack uses)

Source: `unicorn-racing-stack/state_estimation/cartographer/cartographer/mapping/internal/2d/`,
`mapping/2d/`, `sensor/`, `transform/`, `mapping/pose_extrapolator*`.

| Block | Cartographer | Stack setting |
|---|---|---|
| Sensor prep | range filter, `num_accumulated_range_data` (10 subdivisions per scan), voxel + adaptive voxel filter, per-point unwarping with the extrapolated pose | min 0.12, max 50 m, voxel 0.025, adaptive max_length 0.5 / 200 pts |
| Extrapolator | IMU-based gravity/orientation + pose-differencing velocity, odometry optional | `use_imu_data = true`, `use_odometry = false` |
| Local SLAM | real-time correlative scan matcher, then Ceres scan matcher (bicubic grid, translation/rotation priors), motion filter, submaps of N range data with hit/miss probability updates | online CSM on, motion filter max angle 0.1° |
| Global SLAM | constraint builder: fast correlative scan matcher (branch and bound over precomputation grids) on sampled nodes, Ceres refinement; sparse pose adjustment with Huber loss | min_score 0.6, linear window 1.5 m, angular 30°, `optimize_every_n_nodes` 100, odometry weights 0 |
| Pure localization | frozen trajectory from `.pbstream`, trimmer keeps 3 submaps, `optimize_every_n_nodes` 3, global search disabled (self-similar track) | `global_sampling_ratio = 0` |
| Output | `/tracked_pose`, TF (off: EKF owns map→base_link), occupancy grid | publish_to_tf false |

slam_toolbox (read for ideas): multi-resolution correlative matcher with a coarse-to-fine search,
explicit scan-match covariance, SPA solver, loop closure on chains of scans, localization mode
with a rolling buffer of scans on top of a serialized pose graph, lifelong map updates.

## 2. Evaluation first (phase 1, before any SLAM code)

`crates/unicorn-slam-bench` (or a `slam` subcommand of `unicorn-bench`):

**Datasets**
1. **Sim with ground truth.** Drive `unicorn-sim` on `f`, `map_test` and the zoo tracks
   (raceline at several speeds, plus slow manual-like laps) and record scan, true pose, and
   *realistic* odometry and IMU: wheel-slip odometry, gyro bias and noise, scan range noise,
   dropouts, motion distortion (per-beam time over the scan period), 40 Hz scan rate.
   The noise models reuse the `rcs` perturbations where they exist. The truth map is the sim map.
2. **Public real 2D logs with reference relations.** Radish/Freiburg datasets used by
   Kümmerle et al. 2009 (Intel lab, FR079, MIT-CSAIL, ACES, MIT-Killian) with their relation
   files; CARMEN log reader. Cartographer's own 2D backpack bag (Deutsches Museum) if time allows.
3. **Real car.** If the user provides rosbags (open question), a rosbag reader for `/scan`,
   `/imu`, `/odom`; the reference is Cartographer's own offline result plus loop-closure
   consistency. The existing `stack_master/maps/f/f.pbstream` is read (protobuf) to import the
   real map and trajectory if it decodes.

**Metrics:** ATE and RPE vs truth (sim), Kümmerle relation error (public logs), map quality vs
the truth grid (IoU of occupied cells, wall offset), localization error and its tail (p95, max),
divergence count, relocalization success, per-scan latency (mean, p99) and CPU, memory.

**Baselines (measured, our own docker image `unicorn-slam-baseline:jazzy`):**
- Cartographer C++ built from the stack's vendored source with the stack's two lua files.
- slam_toolbox from the jazzy apt package (sync mapping + localization mode).
- `unicorn-pf` (our particle filter port) for the localization comparison.
Data is fed to them as ROS 2 bags written by the bench, so all run on identical input.

## 3. Build phases (each gated on measurements vs the baselines)

| Phase | Content | Gate |
|---|---|---|
| 2 Core | 2D geometry, probability grid (odds lookup tables as Cartographer), range-data insertion with ray casting, voxel and adaptive voxel filter, submap lifecycle | unit tests; grid equals Cartographer's insertion on fixed inputs within float tolerance |
| 3 Local SLAM | pose extrapolator (IMU, odometry, constant velocity), per-point unwarping, real-time correlative matcher, nonlinear matcher (own Gauss-Newton/LM on a bicubic grid; no Ceres), motion filter | odometry-only drift on sim and public logs no worse than Cartographer local SLAM |
| 4 Global SLAM | fast correlative matcher with precomputation grids (branch and bound), constraint builder, sparse pose graph (own LM + sparse Cholesky, Huber loss), background optimization thread | ATE / relation error within Cartographer's 95 % CI or better; loop closures on all public logs |
| 5 Localization | frozen map (own format; import from `.pbstream` and from `.pgm/.yaml`), localization against the map with the same front end, trimmed local submaps, global relocalization by branch and bound with an ambiguity check (fixes the self-similar teleport that forced `global_sampling_ratio = 0`) | sim racing-speed localization error and p99 latency vs Cartographer localization and `unicorn-pf`; zero divergences on the `rcs`-style perturbations |
| 6 ROS 2 node | `ros/src/bin/slam_node.rs`: same topics and frames as cartographer_ros (`/tracked_pose`, `/map`, optional TF, finish/write-map service), launch arg to pick it in place of `cartographer_node`; live closed loop with `unicorn-next` in the sim | live laps with the Rust localizer feeding the driver, equal or better lap stats than with ground-truth-like odom |
| 7 Racing improvements | one at a time with before/after: degeneracy detection along straight corridors, scan-match covariance into the EKF, speed-aware unwarping, rolling-buffer localization (slam_toolbox idea), parameter reduction | each kept only if it beats noise on held-out seeds |

## 4. Parameter policy

Every Cartographer option the stack sets or relies on is listed in `docs/slam/PARAMS.md` with its
class: measured (lidar noise, lidar pose, IMU noise), derived (search windows from max speed and
scan period; resolution from lidar noise), fixed constant (with rationale), or knob. Target: at
most 3 knobs for mapping and localization together.

## 5. Deliverables

- `crates/unicorn-slam` (Apache-2.0, attribution to The Cartographer Authors where ported).
- `crates/unicorn-slam-bench` or a bench subcommand, dataset tools and baseline image Dockerfile.
- `docs/slam/`: PLAN.md (this), SURVEY.md (code reading notes: Cartographer and slam_toolbox),
  PARAMS.md, RESULTS.md (every table with n, CI, dataset version), REAL_CAR.md (map building and
  localization bring-up on the car).
- Pitwall: SLAM metrics (match score, latency, constraint count, localization covariance) and
  a map/trajectory overlay so mapping runs can be replayed.
