# unicorn-slam: results

Every number here is a measurement: n, a 95 % CI (Student t over runs unless stated), and the
dataset version. Raw records: `target/slam-data/results/*.jsonl` (regenerate with the scripts
below; `crates/unicorn-slam-bench/scripts/summarize.py` prints the tables).

## Headline (sim unless stated; final configuration = stack config + wheel odometry in the extrapolator + rotation prior at the prediction + two-step relocalization)

| question | answer (n, 95 % CI) |
|---|---|
| Is the port faithful? | Grid, voxel filters, both correlative matchers identical to libcartographer; LM matcher within 65 µm of Ceres (§1) |
| Local SLAM vs Cartographer, same config | equal within CI on every group, n = 5 each (§2) |
| Mapping vs Cartographer, same config | sim: within CI, lower mean on 5/6 groups (§3); textured walls: equal except 3/10 launches where Cartographer's 3D gravity estimate helps it (§2.1); public logs: **no claim** — under Cartographer's defaults both fail alike on 4/5 logs; on aces (and intel with the stack config) ours holds and Cartographer does not, not root-caused (§6) |
| Mapping vs slam_toolbox (online, both with odometry) | smooth sim walls: 0.22 ± 0.09 vs 3.20 ± 1.3 m (its racing params: 5.13 m), n = 18; textured walls: f 0.094 vs 0.566 m (CIs separate), map_test 0.024 vs 0.344 m (CIs overlap), n = 5 each (§7) |
| Localization accuracy | wheel odometry is the lever: with it Cartographer and ours both stop diverging (0/12); then ours 0.027 ± 0.002 m vs Cartographer 0.030 ± 0.003 (standstill, parity) and 0.035 ± 0.007 (race start); unicorn-pf 0.072 ± 0.008 on the sim map; the stack's configs diverge in 7–9 / 12 runs (§4) |
| Robustness | 0 divergences under dropouts / false returns / 3 cm noise / 20 Hz (n = 12); kidnap recovered in 0.47 s 4/4 (§8.6) |
| Front-end improvements | unaligned local ATE 9.08 ± 2.5 → 0.61 ± 0.15 m (n = 30), held-out 7.69 ± 2.4 → 0.55 ± 0.14 m (§8.1) |
| Latency | front end 2.6 ± 0.2 ms mean, 7.2 ms p99; localization with the graph on a worker thread 3.5 ms mean, 7.4 ms p99 vs unicorn-pf 6.4 / 8.3 ms (§8.5) |
| Live, unicorn-next driving on it | realistic odometry, n = 5: 0 wall hits, 31 laps, mean lap 15.12 ± 0.87 s vs 15.01 ± 0.12 s on the true pose — gate met within noise; the earlier hits were a phantom lateral velocity in our twist read as sideslip by the driver's safety filter (§5.1) |

**Datasets**
- `simgen-2` (sim with ground truth, `slam-bench gen`): `unicorn-sim` dynamics, pure pursuit on
  the stack raceline at speed scale v ∈ {0.5, 0.8, 1.0} (top speed ≈ 4.5 / 7 / 8.8 m/s), 2 laps,
  seeds 1–5 (random start on the line). Tracks `f` and `map_test` (the simulator maps: smooth
  synthetic walls). Sensors (`real` profile): lidar 40 Hz, 1080 beams / 4.7 rad, 30 m, range noise
  σ 0.015 m, 1 % dropouts, 0.2 % false short returns, **per-beam timing** (motion distortion);
  gyro 200 Hz with a constant bias U(±0.01 rad/s) and σ 0.005 rad/s; wheel odometry 50 Hz
  (scale error U(±3 %), σ 0.05 m/s, yaw rate from Ackermann, so wrong under slip).
- `carmen-3` (public, Kümmerle et al. 2009 relations): intel, aces, fr079, mit-csail,
  mit-killian from ais.informatik.uni-freiburg.de/slamevaluation (SHA256 in
  `slam_datasets/freiburg/SHA256SUMS`), parsed by our own reader. No IMU, no beam timing.
- The stack's real map `f.pbstream` decodes (2053 nodes, 23 submaps, 5069 constraints, 1053 loop
  closures) and loads as a frozen map; there is no real-car log with ground truth (open question
  in PLAN.md), so no real-car accuracy number is claimed.

**Baselines** (image `unicorn-slam-baseline:jazzy`, built by
`crates/unicorn-slam-bench/docker/build_baseline.sh`): Cartographer 2.0.9004 C++ built from the
stack's vendored source, run with the stack's own `mapping_2d.lua` / `localization_2d.lua` (only
frame names overridden: `baseline/cartographer/*.lua`); offline node for mapping, live
`cartographer_node` + `ros2 bag play` at 1× for localization (`/tracked_pose` recorded).
slam_toolbox (apt) is installed in the image; its runs are not done yet (§7).
unicorn-pf with the stack's `pf.yaml`. All systems get the same scans/IMU/odometry.

## Configurations (every comparison row names one of these)

| name | Cartographer C++ (lua in `baseline/cartographer/`) | ours (code) |
|---|---|---|
| **stack-map** | `bench_mapping.lua` = the stack's `mapping_2d.lua`, frame names only | `LocalOptions::stack_mapping` + `PoseGraphOptions::stack_mapping` |
| **stack-map-noimu** (CARMEN) | `bench_mapping_noimu.lua` = `mapping_2d.lua` + `use_imu_data=false`, `use_odometry=true`, 1 subdivision / 1 scan per match | same options, no IMU, odometry in the extrapolator |
| **upstream** (CARMEN) | `bench_upstream_noimu.lua` = Cartographer's own defaults (`map_builder.lua`, `trajectory_builder.lua`, `pose_graph.lua`) + the same 3 input adaptations; graph odometry weights 1e5 | `LocalOptions::cartographer_default` + `PoseGraphOptions::cartographer_default` (incl. the graph odometry residuals) |
| **stack-loc** | `bench_localization.lua` = the stack's `localization_2d.lua` (+ `mapping_2d.lua`), frame names only, live `cartographer_node`, initial pose via `/start_trajectory` | `LocalOptions::stack_localization` + `PoseGraphOptions::stack_localization` |
| **stack-loc+odom** | `bench_localization_odom.lua` = stack-loc + `use_odometry=true` (graph odometry weights stay 0) | stack-loc + wheel odometry in the extrapolator |
| **stack-loc+EKF** | stack-loc output through a replica of the stack's `ekf_localization` (`ekf_cartographer.yaml`, `src/ekf.rs`) | — |
| **final** | — | stack-loc+odom + rotation prior at the prediction + two-step relocalization (+ graph on a worker thread in the node) |
| unicorn-pf | — | stack `pf.yaml`, `OdomModel::Velocity` |
| slam_toolbox default / racing | packaged `mapper_params_online_sync.yaml` / + `minimum_time_interval 0`, travel 0.1 m / 0.1 rad, laser range 30 m; always with wheel odometry (it requires the odom frame) | — |

## 1. Phase 2: port parity with Cartographer C++

`crates/unicorn-slam/tests/cartographer_parity.rs` against golden output from
libcartographer (`baseline/parity/run_parity.sh`, the vendored source):

| component | result |
|---|---|
| probability grid after 6 range-data inserts (hits, misses, sub-pixel rays, growth) | 160 000 / 160 000 cells identical |
| voxel filter (randomised, minstd_rand0) and adaptive voxel filter | identical point selection |
| real-time correlative matcher | identical pose and score |
| fast correlative matcher (branch and bound, depth 7) | identical pose and score |
| nonlinear matcher (our LM vs Ceres, mapping and localization weights) | Δpos 65 µm / 28 µm, Δθ 1.6 µrad / 0.5 µrad, equal cost (1e-6) |

## 2. Phase 3: local SLAM vs Cartographer local SLAM (sim, stack mapping config)

ATE after SE(2) alignment, n = 5 seeds per row (29 for Cartographer overall: one bag failed).

| group | system | ATE m | RPE 1 m % | yaw RMSE ° |
|---|---|---|---|---|
| f v0.5 | Cartographer local | 0.211 ± 0.062 | 1.31 ± 0.71 | 0.98 ± 0.59 |
| f v0.5 | **ours** | 0.238 ± 0.14 | 1.38 ± 0.94 | 0.93 ± 0.46 |
| f v0.8 | Cartographer local | 0.436 ± 0.42 | 2.48 ± 1.6 | 0.86 ± 0.35 |
| f v0.8 | **ours** | 0.355 ± 0.32 | 2.46 ± 1.5 | 0.73 ± 0.18 |
| f v1.0 | Cartographer local | 0.691 ± 0.61 | 3.59 ± 2.0 | 1.30 ± 0.65 |
| f v1.0 | **ours** | 0.655 ± 0.75 | 3.62 ± 2.2 | 1.13 ± 0.84 |
| map_test (all v) | Cartographer local | 7.9 – 8.6 | 5.3 – 11 | 51 – 61 |
| map_test (all v) | **ours** | 6.3 – 9.4 | 5.9 – 10.5 | 45 – 72 |

Latency, ours: 2.6 ± 0.24 ms mean, 7.2 ± 0.7 ms p99 per scan (n = 30 runs, 1 thread).
**Gate met:** ours is within Cartographer's CI on every group.

**Both fail on `map_test`, the same way.** The simulator's walls are smooth: arcs are invariant
to a rotation about their centre and straights to a translation along them. Cartographer's
nonlinear matcher puts its rotation prior on the correlative matcher's result, not on the gyro
prediction, and the correlative penalty (weight 0.1) is negligible, so range noise walks the pose
along the degenerate direction (yaw error −1° → −69° within 2 s, then constant). Noise ablation
on `map_test` v0.5 seed 1 (ours, aligned ATE): clean 0.33 m; +range noise 2.71 m; +dropouts
0.32; +false returns 0.59; +gyro bias 0.59; +distortion 0.29; all (`real`) 4.96 m. Range noise
alone drives the slide. (Cartographer cannot run the `clean` set: with zero beam time its 10-way
scan subdivision drops data.)

**Race start on `f`:** the start is on a long straight. With the extrapolator starting at zero
velocity and no odometry (the stack's `use_odometry = false`), local SLAM of both systems stays
put for the first ~1.3 s (5 m of travel at 9 m/s² launch), so the map is compressed there. The
aligned ATE above hides this; unaligned it is the 5–6 m offset seen in localization (§4).

### 2.1 Sim geometry vs algorithm: textured walls

The simulator's walls are smoother than a real track. `slam-bench texture-map` writes a copy of
each simulator map with wall roughness (each wall-surface cell grows a bump of up to 5 cm with
probability 0.3) and 5 cm posts along the walls; datasets on it use the same seeds (6–10), speed
(v0.8), standstill and sensor model as the smooth set (`sim_rough`, `scripts/eval_rough.sh`).
ATE: aligned for local and mapping rows, unaligned for localization; n = 5 per cell.

| track | row (config) | smooth ATE m | rough ATE m | smooth / rough worst max m | smooth / rough runs err>0.5 m |
|---|---|---|---|---|---|
| f | local, stack-map (Cartographer) | 0.288 ± 0.361 | 0.106 ± 0.037 | 5.97 / 0.38 | 1 / 0 |
| f | local, stack-map (ours) | 0.486 ± 0.836 | 0.334 ± 0.620 | 5.58 / 4.10 | 2 / 1 |
| f | local, final (ours) | 0.153 ± 0.077 | 0.132 ± 0.054 | 0.48 / 0.40 | 0 / 0 |
| f | mapping, stack-map (Cartographer) | 0.176 ± 0.404 | 0.026 ± 0.003 | 5.78 / 0.21 | 1 / 0 |
| f | mapping, stack-map (ours) | 0.148 ± 0.284 | 0.104 ± 0.211 | 6.39 / 4.62 | 2 / 1 |
| f | localization, stack-loc (ours) | 1.204 ± 2.494 | 1.018 ± 2.673 | 6.03 / 6.29 | 2 / 1 |
| f | localization, final (ours) | 0.062 ± 0.019 | 0.060 ± 0.009 | 0.38 / 0.29 | 0 / 0 |
| f | localization, unicorn-pf | 0.075 ± 0.005 | 0.045 ± 0.002 | 0.38 / 0.14 | 0 / 0 |
| map_test | local, stack-map (Cartographer) | 9.082 ± 2.949 | 0.047 ± 0.062 | 33.49 / 0.33 | 5 / 0 |
| map_test | local, stack-map (ours) | 7.803 ± 2.658 | 0.309 ± 0.495 | 27.43 / 1.71 | 5 / 2 |
| map_test | local, final (ours) | 0.365 ± 0.190 | 0.025 ± 0.047 | 1.08 / 0.16 | 4 / 0 |
| map_test | mapping, stack-map (Cartographer) | 8.091 ± 5.282 | 0.046 ± 0.061 | 33.50 / 0.33 | 5 / 0 |
| map_test | mapping, stack-map (ours) | 6.567 ± 2.742 | 0.165 ± 0.242 | 23.31 / 2.18 | 5 / 2 |
| map_test | localization, stack-loc (ours) | 1.223 ± 1.751 | 0.108 ± 0.151 | 9.96 / 1.90 | 5 / 1 |
| map_test | localization, final (ours) | 0.066 ± 0.013 | 0.019 ± 0.017 | 0.22 / 0.09 | 0 / 0 |
| map_test | localization, unicorn-pf | 0.092 ± 0.038 | 0.026 ± 0.008 | 0.99 / 0.13 | 4 / 0 |

Reading:
- **Mostly sim geometry.** On `map_test` with texture, Cartographer local SLAM and mapping go from
  9.1 / 8.1 m to 0.05 m; our port with the same stack config from 7.8 / 6.6 m to 0.31 / 0.17 m.
  The smooth-track failures in §2–§3 are largely the simulator's featureless walls.
- **Algorithm, still:** the adopted front end ("final") is the most robust row on both geometries,
  and the only one with no run over 0.5 m on either track.
- **A remaining parity gap, explained.** With the stack config our port is worse than
  Cartographer on 3 of 10 textured runs (f s10, map_test s8 and s10): it lags at the launch after
  the 3 s standstill (2.7 m behind 1 s after a 9 m/s² launch) where Cartographer does not.
  Diagnosis on f s10: Cartographer without IMU freezes the same way (aligned ATE 0.48 m, max
  5.55 m; ours without IMU 1.09 / 3.68), and so does Cartographer with the IMU's horizontal
  acceleration zeroed (0.48 / 5.60). So the difference is Cartographer's 3D gravity estimate: its
  `ImuTracker` reads the car's forward acceleration as a tilt of gravity, and the
  gravity-aligned projection of the scan then shortens it along the direction of travel, which
  happens to drag the match forward during a hard launch. Our 2D port treats gravity alignment as
  the identity (documented in `extrapolator.rs`). The adopted configuration does not depend on
  this (odometry carries the launch): on those three seeds it localizes at 0.016–0.050 m.

## 3. Phase 4: global SLAM (mapping)

**Sim** (stack mapping config, aligned ATE, n = 5 per row):

| group | Cartographer (global) | ours (mapping) |
|---|---|---|
| f v0.5 | 0.081 ± 0.13 | **0.061 ± 0.090** |
| f v0.8 | 0.381 ± 0.47 | **0.240 ± 0.24** |
| f v1.0 | 0.643 ± 0.69 | **0.523 ± 0.76** |
| map_test v0.5 | 8.24 ± 4.0 (n = 4) | 9.59 ± 2.0 |
| map_test v0.8 | 6.12 ± 2.5 | 5.49 ± 1.1 |
| map_test v1.0 | 8.61 ± 2.7 | 6.16 ± 1.6 |

**Gate met on sim:** within Cartographer's CI everywhere (mean lower on 5 of 6 groups). Both
fail on `map_test` (front end, §2). Example (f v0.8 seed 1): 1782 nodes, 1498 loop closures, 18
optimizations, final optimization 25 ms; front end 3.1 ms mean / 6.6 ms p99.

**Public logs:** see §6 (re-run with the corrected input adaptation in progress).

## 4. Phase 5: localization (sim, `f`)

`scripts/eval_loc.sh`: datasets `simgen-3` with a **3 s standstill** before the start (the car
on the grid while localization starts, as on the car), seeds 1–4 × v ∈ {0.5, 0.8, 1.0}
(n = 12; seed 5 built the Cartographer map). Unaligned ATE vs truth (the map frame is the truth
frame; for the Cartographer-built map the world←map transform of its own mapping run is used).
Two maps: the simulator's map (`f.yaml`, walls only as a lidar would see them) and the map
Cartographer built from `f_v0.5_s5` (its best mapping run, ATE 0.020 m; `.pbstream`, 23 submaps).
Cartographer runs live (`cartographer_node`, bag at 1×, initial pose via `/start_trajectory`).
"ours" rows are the same binary with three configurations: *stack* = the Cartographer
localization config ported as is; *odom* = + wheel odometry in the extrapolator; *final* = +
rotation prior at the prediction + two-step relocalization (§8.4).

Cartographer rows are from the corrected harness (§4.1: initial pose composed with trajectory 0's
first node; an earlier version was 0.20 m / 0.9° off and made Cartographer look 3× worse — that
claim is withdrawn). "runs > 0.5 m" counts runs with any pose more than 0.5 m off.

**Standstill set** (3 s on the grid, then the race start):

| system (config) | map | ATE m | p95 m | max m | runs > 0.5 m | RPE 1 m % | latency mean / p99 ms |
|---|---|---|---|---|---|---|---|
| Cartographer C++ (stack-loc) | Carto | 1.01 ± 1.1 | 1.58 ± 1.6 | 2.00 ± 1.5 | 7 / 12 | 5.24 ± 2.3 | — |
| Cartographer C++ (stack-loc+odom) | Carto | 0.0299 ± 0.0032 | 0.054 ± 0.005 | 0.071 ± 0.010 | 0 / 12 | 1.23 ± 0.09 | — |
| Cartographer C++ (stack-loc+EKF, as on the car) ² | Carto | 1.02 ± 1.1 | 1.60 ± 1.6 | 2.00 ± 1.6 | 6 / 12 | 5.09 ± 2.2 | — |
| unicorn-pf | sim | 0.072 ± 0.008 | 0.142 ± 0.017 | 0.333 ± 0.070 | 2 / 12 | 3.89 ± 0.25 | 6.4 / 8.3 |
| ours (stack-loc) | Carto | 1.11 ± 1.2 | 1.54 ± 1.5 | 2.01 ± 1.4 | 7 / 12 | 5.10 ± 2.1 | 7.5 / 26.7 |
| ours (stack-loc+odom) | Carto | 0.0269 ± 0.0018 | 0.049 ± 0.003 | 0.058 ± 0.004 | 0 / 12 | 0.99 ± 0.12 | 7.6 / 24.6 |
| **ours (final)** | Carto | **0.0268 ± 0.0019** | **0.049 ± 0.003** | **0.059 ± 0.004** | 0 / 12 | 0.99 ± 0.12 | 3.5 / 7.4 (graph thread, §8.5) |
| ours (stack-loc) | sim | 1.51 ± 1.2 | 2.00 ± 1.3 | 2.37 ± 1.3 | 10 / 12 | 5.70 ± 2.0 | 4.1 / 10.7 |
| ours (final) | sim | 0.067 ± 0.011 | 0.162 ± 0.038 | 0.251 ± 0.067 | 0 / 12 | 1.23 ± 0.11 | 6.1 / 31.0 |

**Race-start set** (no standstill: launch from the first scan):

| system (config) | map | ATE m | p95 m | max m | runs > 0.5 m |
|---|---|---|---|---|---|
| Cartographer C++ (stack-loc) | Carto | 1.38 ± 1.2 | 2.04 ± 1.6 | 2.61 ± 1.5 | 9 / 12 |
| Cartographer C++ (stack-loc+odom) | Carto | 0.0345 ± 0.0070 | 0.066 ± 0.023 | 0.105 ± 0.036 | 0 / 12 |
| Cartographer C++ (stack-loc+EKF, as on the car) ² | Carto | 1.38 ± 1.1 | 2.11 ± 1.7 | 2.68 ± 1.5 | 9 / 12 |
| unicorn-pf | sim | 0.075 ± 0.007 | 0.154 ± 0.017 | 0.342 ± 0.047 | 0 / 12 |
| ours (stack-loc) | Carto | 1.58 ± 1.6 | 2.01 ± 1.8 | 2.52 ± 1.7 | 9 / 12 |
| **ours (final)** | Carto | **0.0270 ± 0.0021** | **0.049 ± 0.003** | **0.059 ± 0.004** | 0 / 12 |
| ours (final) | sim | 0.073 ± 0.011 | 0.182 ± 0.042 | 0.265 ± 0.066 | 0 / 12 |

- **What actually matters is wheel odometry in the extrapolator** (the stack runs
  `use_odometry=false`): it takes both Cartographer and our port from 7–9 / 12 diverging runs to
  0 / 12. With odometry, ours and Cartographer are at parity on the standstill set (0.027 vs
  0.030 m, CIs overlap) and ours is ahead at a race start (0.027 ± 0.002 vs 0.035 ± 0.007 m mean,
  max 0.059 vs 0.105 m; CIs just separate).
- The stack's own Cartographer configuration fails here in 7 / 12 (standstill) and 9 / 12
  (race-start) runs: the start-straight freeze of §2.
- unicorn-pf on the sim map vs ours on the sim map: 0.072 vs 0.067 m mean (overlap), but its
  worst case is larger (max 0.33 vs 0.25 m; 2 / 12 runs with a pose > 0.5 m vs 0 / 12) and its
  RPE is 3× ours.
- ² **Cartographer + the stack's EKF** (`src/ekf.rs`: a replica of robot_localization's 2D
  model with `ekf_cartographer.yaml`: `/tracked_pose` x, y, yaw with variance 0.01 from
  `pose_to_odom_node.py`, `/vesc/odom` vx and yaw rate with zero covariance, clamped to 1e-9 as
  robot_localization does, default process noise, 100 Hz output) changes nothing: it trusts
  Cartographer's pose at σ = 0.1 m, so when Cartographer freezes at the start the EKF follows;
  the wheel odometry only enters its velocity. Measured in a repeat run of the Cartographer
  rows (`loc_carto_v3*.jsonl`): Cartographer alone 6 / 12 and 9 / 12 diverging runs in that
  repeat (7 / 12 and 9 / 12 in the first), with the EKF 6 / 12 and 9 / 12.

**Relocalization** (lost → ambiguity-checked full-map search; §8.4 adds the two-step check):
lost threshold = midpoint of the measured map-score distributions (f v0.8 seed 3, n = 1838 scans
each): localized p1 0.372 / p5 0.425 / median 0.578; lost (2 m, 0.5 rad initial error) median
0.108 / p95 0.124 → 0.25. Same run: without relocalization the 2 m / 0.5 rad initial error never
recovers (ATE 8.44 m); with it, it recovers within 10 scans (0.25 s; ATE 0.150 m); with no
initial pose at all, global initialization succeeds (ATE 0.047 m). One full-map search costs
0.26–0.67 s on one core (n = 50+ searches in the live runs).

**Stress (rcs-style):** see §8.6.

### 4.1 Note on the stack: `start_trajectory` initial-pose frame (stack unchanged)

What the stack does: `stack_master/scripts/set_initial_pose_node.py:95-106` turns an RViz
`/initialpose` (a pose in `map`) into `StartTrajectory{use_initial_pose: true, initial_pose:
<that pose>, relative_to_trajectory_id: 0}`.

What Cartographer does with it:
1. `cartographer_ros/src/node.cpp:612-617` stores `relative_pose = initial_pose` with
   `to_trajectory_id = 0` and **timestamp `rclcpp::Time(0)`** (the Unix epoch).
2. `cartographer/mapping/internal/2d/pose_graph_2d.cc:1115-1118`
   (`ComputeLocalToGlobalTransform`, before the new trajectory has a submap) returns
   `GetInterpolatedGlobalTrajectoryPose(0, time) * relative_pose`.
3. `pose_graph_2d.cc:1053-1056`: at a time before every node, that interpolation returns the
   global pose of trajectory 0's **first node**.

So the initial pose is interpreted relative to trajectory 0's first node, not in the `map`
frame. The two agree only if that node is at the map origin. On the stack's real map
`f.pbstream` it is at (0.020 m, 0.002 m, 0.13°) (measured with `slam-bench pbstream-traj
--trajectory 0`), so the effect today is ≈ 2 cm, harmless. It becomes an error equal to node 0's
pose for a map whose first node is not at the origin (a map continued from a loaded state, a map
built from a trajectory started with an initial pose, or a merged map).

Minimal repro (in `unicorn-slam-baseline:jazzy`): build a map with `cartographer_offline_node`,
then load it with `-load_state_filename map.pbstream -load_frozen_state=true
-start_trajectory_with_default_topics=false`, call `/start_trajectory` with
`use_initial_pose: true, relative_to_trajectory_id: 0` and pose P, and play the bag: the first
`/tracked_pose` is `node0_global · P`, not P. Our harness had first composed with the last
submap's local→global transform instead (0.20 m / 0.9° on the benchmark map) and was corrected
to node 0 (`scripts/eval_loc.sh`); the Cartographer rows in §4 are from the corrected harness.

## 5. Phase 6: live closed loop (ROS 2, sim, unicorn-next driving)

`ros/slam_live.sh <slam|truth> 150 <out>` (container `ur-slam-live-*`, ROS domain 63):
`race_sim_slam.launch.xml` runs the Rust stack on the Rust simulator (`f`) with `zoo_driver`
(unicorn-next); `slam_node` localizes on the sim map from `/scan` and wheel odometry. With
`slam` the driver is remapped to `/slam/odom`; with `truth` it drives on the simulator's pose
while `slam_node` still runs (same CPU load). Laps, wall contacts and the live error of
`slam_node` vs the simulator truth are measured from outside (`run_scenario.py`,
`slam_live_monitor.py`). Each run: 150 s after a ~55 s startup.

**Odometry is realistic only from v3 on**: the gym's `/vesc/odom` carries the *true* pose, so
v1/v2 fed `slam_node` perfect odometry. `ros/slam_odom_noise.py` integrates the gym's twist with
a per-run scale error U(±3 %), σ 0.05 m/s speed noise and a yaw-rate bias U(±0.01 rad/s) +
σ 0.02 rad/s noise, and `slam_node` uses that (`/slam/wheel_odom`).

| build | driver pose | runs | laps (s) | wall contact | slam error mean / p95 / max m | slam latency mean / p99 ms |
|---|---|---|---|---|---|---|
| v1 (perfect odom, scan-rate output) | slam | 3 | 14.45–14.58 (6 laps total) | **2 / 3** | 0.027–0.029 / 0.036 / 0.09 | 3.2 / 7.3 |
| v1 | truth | 2 | 14.83–15.43 (12 laps) | 0 / 2 | — | — |
| v4 (noisy odom, odom-rate output, guards) | slam | 3 | 15.28–16.05 (14 laps); run 2 stalled after 2 laps | **0 / 3** | 0.061–0.072 / 0.20–0.37 / 0.43–0.60 | 2.6–3.6 / 6.7–8.7 |
| v4 | truth | 3 | 14.68–15.49 (18 laps) | 0 / 3 | 0.067–0.076 / 0.15–0.36 / 0.36–0.69 | 3.4–3.6 / 8.7–9.6 |
| v5 (+ two-step relocalization, graph on a worker thread) | slam | 3 | 15.46–16.28 (12 laps) | **1 / 3** (lap 1, 4.5 s after start) | 0.038–0.068 / 0.08–0.32 / 0.13–0.64 | 1.9–2.8 / 3.1–4.2 |
| v5 | truth | 3 | 14.65–15.38 (18 laps) | 0 / 3 | 0.065–0.074 / 0.17–0.36 / 0.23–0.65 | 2.7–2.8 / 4.0 |

What changed between v1 and v4, each found from a failed run:
- **Output rate and twist** (v1 → v2): v1 published the pose at the scan rate (40 Hz) with a
  yaw rate differentiated from poses; the truth topic the driver was tuned on is 80 Hz with the
  true yaw rate. v2 publishes on every odometry message, extrapolated with a separate output
  extrapolator (as cartographer_ros keeps one for `/tracked_pose`), twist from the
  extrapolator (wheel speed, gyro/odometry yaw rate).
- **Odometry jump guard** (v2 crash, 519 m error): the scenario runner teleports the car at
  engage; the "odometry" (truth) jumped and the velocity estimate exploded. Odometry history now
  restarts when a step implies > 30 m/s.
- **Stale relocalization** (v3: 2/2 slam runs hit a wall): the async relocalization applied a
  pose found for a scan ~400 ms earlier (≈3 m at speed) and restarted the trajectory there.
  Now the correction is computed against the pose reported for that scan and carried to the
  current pose; a correction under the divergence threshold (0.5 m / 10°) confirms the estimate
  and is ignored. The live map raises false "lost" alarms at one place on `f` every lap; they
  are now all confirmations. *Superseded (§8.8): "ignored" discarded real 0.1–0.3 m errors;
  close results are now refined and applied.*

**v4/v5 status (before the §5.1 fix):** over v4 + v5 (realistic odometry, n = 6 runs each):
- wall contacts: 1 / 6 driving on `slam_node` vs 0 / 6 on the true pose. In the v5 crash the
  localization error at impact was 0.09–0.13 m and < 0.8° (per-sample log `live_err.csv`): it
  happened in lap 1 at 6.7 m/s at the corner near (13.4, 4.8) where unicorn-next also logs
  "no safe command" safety-filter overrides when it drives on the true pose; its margin there is
  smaller than our error;
- one v4 run stalled after two laps without contact (cause not identified);
- laps ≈4 % slower on `slam_node` (15.5–16.3 s vs 14.7–15.5 s).
- Where the error comes from (v5 run 1, samples > 0.2 m, n = 976 of 12 608): 94 % lie at the exit of the long left
  straight and on the top straight (x 0–10 m, y 14–18 m): along-track position on the straight
  is carried by odometry, whose scale is off by 2–3 % (the front end's information along the
  direction of motion never exceeds the prior there, §8.3).

### 5.1 Root cause of the v1 wall hits

v1 had perfect odometry, so odometry was not it. Reproduced exactly (`slam_v1_output:=true`
restores v1's output path: scan-rate output, differentiated yaw rate, no relocalization, inline
graph; perfect `/vesc/odom`) with every `/slam/odom` and truth message logged
(`slam_live_monitor.py` → `live_stream.csv`): **2 / 5 wall hits + 1 run stalled at 3 laps**
(`target/slam-data/live/repro_v1_*`). In the crash of `repro_v1_1`:
- pose error at impact ≤ 0.035 m (max over the whole run 0.035 m); no relocalization; message
  age 4 ms mean / 7 ms p99; largest gap 45 ms; speed and yaw rate within ~0.1 of the truth;
- but `twist.linear.y` (our pose-differenced velocity rotated into the body frame) was −0.5 …
  −0.7 m/s at 4–6 m/s through the corners before the impact (and ~0.2 m/s on the start
  straight), while the simulator's truth twist has `linear.y = 0` always;
- unicorn-next's safety filter takes the sideslip angle as `beta = atan2(odom.vy, odom.vx)`
  (`crates/unicorn-next/src/filter.rs:454-455`): a phantom ≈7° sideslip → "no safe command"
  overrides → wall.

Fix (`slam_node` only): `twist.linear.y = 0`, `linear.x` = speed along the heading, as the
simulator and wheel odometry publish (`lateral_velocity:=true` keeps the old behaviour for
diagnosis). A/B in the same reproduction configuration and in the full configuration: see the
table below. unicorn-next's own wall rate on the true pose in this scenario: 0 / 8 runs (v1 2,
v4 3, v5 3); its documented time-trial record is 0 crashes in 60 runs (docs/next/RESULTS.md §2).

A/B (each run 150 s after start-up, ROS domain 63, `target/slam-data/live/`):

| configuration | runs | wall hits | laps | per-run mean lap (s) | slam error mean / p95 / max m | max \|vy\| published |
|---|---|---|---|---|---|---|
| v1 reproduction (vy published) | 5 | **2** (+1 stalled at 3 laps) | 16 | 14.56 ± 0.35 | 0.028–0.030 / 0.034–0.051 / 0.035–0.132 | 0.69–1.43 m/s |
| v1 reproduction, only `vy = 0` | 5 | **0** | 30 | 14.81 ± 0.02 | 0.029–0.031 / 0.058–0.066 / 0.132–0.158 | 0 |
| **v6 = final config, realistic odometry, `vy = 0`** | 5 | **0** | 31 | 15.12 ± 0.87 | 0.047–0.101 / 0.17–0.35 / 0.33–0.72 | 0 |
| unicorn-next on the true pose (v4 + v5) | 6 | 0 | 36 | 15.01 ± 0.12 | — | 0 (truth) |

The v4/v5 runs (incl. the v5 wall hit and the v4 stall) still published the lateral velocity.

**Phase-6 gate: met within noise.** With realistic odometry, unicorn-next driving on `slam_node`:
0 / 5 wall hits (truth 0 / 6), all runs complete (31 laps), mean lap 15.12 ± 0.87 s vs
15.01 ± 0.12 s on the true pose (equal within CI; n = 5, the slam CI is wide). Not "better".

## 6. Public logs (CARMEN, Kümmerle relations) — no claim

Relation errors (mean ± sd over relations; n relations: intel 2984, aces 1279, fr079 1685,
mit-csail 1172, mit-killian 4677); one run per system and log; configs per the table at the top.
**These logs do not give a fair head-to-head yet** (see the diagnosis below), so no row here is a
claim about the algorithms.

**Input fixes found on the way.** (1) The logs carry two odometry streams (the odometry of every
`FLASER` line and separate `ODOM` lines) that disagree: merged, 16 456 consecutive steps imply
> 5 m/s or > 10 rad/s, with time steps down to 6 µs. `import-carmen` now keeps one stream (the
per-scan odometry, `UR_SLAM_CARMEN_NO_ODOM_LINES=1`, dataset `carmen_flaserodom`). (2) No beam
timing exists; synthesising the SICK sweep timing changed little for Cartographer with one
subdivision per scan and hurt ours on intel (0.025 → 0.051 m), so the rows use none.

| log | stack-map-noimu, Cartographer | stack-map-noimu, ours | upstream, Cartographer | upstream, ours |
|---|---|---|---|---|
| intel | 3.356 m / 67.8° | 0.168 m / 0.58° | 2.455 m / 57.4° | 3.891 m / 36.7° |
| aces | 1.249 m / 1.8° | 0.0415 m / 0.35° | 1.552 m / 5.3° | 0.051 m / 1.0° |
| fr079 | 4.115 m / 11.0° | 2.422 m / 4.4° | 4.409 m / 18.7° | 5.020 m / 21.9° |
| mit-csail | 1.159 m / 3.6° | 1.851 m / 5.8° | 1.548 m / 4.2° | 1.682 m / 5.4° |
| mit-killian | 3.102 m / 1.3° | 3.624 m / 3.2° | 47.30 m / 15.6° | 50.94 m / 13.6° |

(translation mean / rotation mean; single odometry stream; one run each.)

Under Cartographer's own defaults the two systems behave alike on 4 of 5 logs (all four fail);
on aces, and on intel with the stack config, ours holds where Cartographer does not.

Diagnosis so far (intel, the largest gap):
- Without odometry both diverge (Cartographer 189 m, ours 3437 m, 2–5 loop closures in > 12 000
  nodes): at this log's 5 Hz scan rate the front end needs odometry.
- With odometry ours holds and Cartographer does not; during an in-place rotation at t ≈ 35 s
  Cartographer's local heading flips by ≈ 180° against ours (and against its own later poses).
  Our components match libcartographer on fixed inputs (§1), so the difference is in how the
  odometry reaches the extrapolator (cartographer_ros's odometry/TF path, or the 3D ImuTracker
  driven by odometry angular velocity without an IMU). **Not root-caused**; until it is, these
  rows say nothing about which system is better on public logs.
- On fr079, mit-csail and mit-killian both systems fail under both configurations; Cartographer's
  published results on these logs use per-log tuned configurations, which were not reproduced here.
- Our earlier intel result (0.0254 m with both odometry streams) is not repeatable with the clean
  single stream (0.168 m): it was partly luck of the input.

Robustness fix found here: with a diverged pose the map export grew one grid without bound and
aborted (capacity overflow). Grids are now capped at 8192 cells per side (410 m at 5 cm); range
data outside is dropped (`grid.rs`, `inserter.rs`; test `growth_cap`).

## 7. slam_toolbox (mapping, online trajectories)

`scripts/eval_st.sh`: slam_toolbox 2.x (Jazzy apt) `sync_slam_toolbox_node` (a lifecycle node:
configured and activated by the harness, as its launch files do), always with wheel odometry
(it requires the odom frame), bag at 1×, `map → base_link` recorded at every scan. Two parameter
sets: **default** = the packaged `mapper_params_online_sync.yaml` (only `base_frame`), which
processes at most 2 scans/s (`minimum_time_interval 0.5`, travel 0.5 m / 0.5 rad); **racing** =
`minimum_time_interval 0`, travel 0.1 m / 0.1 rad, `max_laser_range 30`, rest packaged.
Compared with our mapping (final configuration: also with odometry) per-scan **online** poses
and our final optimized nodes. Aligned ATE / RPE, seeds 1–3 × v ∈ {0.5, 0.8, 1.0}:

| track (n) | slam_toolbox default | slam_toolbox racing | ours online | ours optimized |
|---|---|---|---|---|
| f (9) | 0.92 ± 0.16 m (max 3.15) | 1.21 ± 0.45 m (max 3.10) | 0.068 ± 0.012 m (max 0.31) | 0.032 ± 0.006 m |
| map_test (9) | 5.49 ± 1.04 m (max 14.0) | 9.05 ± 1.38 m (max 27.9) | 0.372 ± 0.091 m (max 1.35) | 0.192 ± 0.057 m |
| RPE 1 m, all (18) | 7.2 ± 0.9 % | 16.0 ± 5.9 % | 2.3 ± 0.6 % | 1.1 ± 0.2 % |

More scans made slam_toolbox worse here, not better. Both sets are on the smooth simulator walls,
where every scan matcher struggles (§2.1). **Textured walls** (§2.1 maps, seeds 6–10, v0.8,
n = 5 per track; slam_toolbox default):

| track | slam_toolbox online | ours online | ours optimized |
|---|---|---|---|
| f | 0.566 ± 0.315 m (max 2.08), RPE 4.2 % | 0.094 ± 0.054 m (max 0.40), RPE 1.1 % | 0.031 ± 0.010 m |
| map_test | 0.344 ± 0.907 m (max 2.75), RPE 3.9 % | 0.024 ± 0.044 m (max 0.15), RPE 1.6 % | 0.019 ± 0.029 m |

On textured walls slam_toolbox improves 2–16×; ours is still ahead on `f` (CIs separate), on
`map_test` the CIs overlap. Caveat: our final configuration also uses the gyro (rotation prior),
which slam_toolbox has no input for; both use the same wheel odometry.
slam_toolbox's localization mode and the CARMEN logs were not run with it.

## 8. Phase 7: improvements (one at a time, measured)

### 8.1 + 8.2 Wheel odometry in the extrapolator; rotation prior at the prediction

Front end only (local mode), unaligned ATE (it includes the race-start freeze), `simgen-2`
seeds 1–5, both tracks, 3 speeds (n = 30 per system; `results/ab_local.jsonl`):

| system | ATE m | max m | RPE 1 m % | yaw RMSE ° |
|---|---|---|---|---|
| stack config (Cartographer port as is) | 9.08 ± 2.5 | 19.5 ± 6.1 | 4.99 ± 1.2 | 55.8 ± 20 |
| + rotation prior at prediction | 3.87 ± 1.2 | 5.24 ± 1.4 | 3.07 ± 0.84 | 4.25 ± 1.3 |
| + wheel odometry | 8.87 ± 3.2 | 20.9 ± 7.5 | 2.23 ± 0.46 | 57.1 ± 21 |
| **+ both (adopted)** | **0.61 ± 0.15** | **1.51 ± 0.40** | **1.16 ± 0.082** | **3.78 ± 1.1** |

Per track: on `f` odometry alone is best (0.24–0.27 m) and adding the rotation prior costs a
little (0.27–0.41 m, overlapping CIs; the gyro bias of up to 0.01 rad/s pulls the prior); on
`map_test` only the combination works (0.70–1.16 m vs 14–18 m). Both effects are needed: odometry
fixes the along-track freeze, the gyro-anchored rotation prior fixes the slide on arcs.

**Held-out validation** (fresh seeds 6–10, `simgen-3` with a 3 s standstill, n = 30;
`results/val_local.jsonl`): adopted 0.55 ± 0.14 m vs stack 7.69 ± 2.4 m; RPE 1.14 ± 0.095 vs
6.19 ± 1.6 %/m; yaw 3.16 ± 0.99 vs 43.7 ± 15°. Kept.

### 8.3 Online odometry-scale calibration (reverted)

Idea: estimate the wheel-odometry scale from matched vs odometry distance over scan intervals
where the match observes the direction of motion better than the translation prior
(information along the motion > prior weight² = 100), and scale the odometry velocity.
Measured (held-out `sim_val` localization, n = 30): bit-identical to without it. Reason: the
largest information along the direction of motion seen in a whole run is 48.5 < 100 (f v0.8
seed 6): on these tracks the front end's along-track position is always prior-dominated, so the
estimator never received an interval. **Reverted** (no code kept).

### 8.4 Two-step relocalization (kept)

A single accepted full-map search was applied immediately. On `map_test` v1.0 seed 7 it accepted
a match on a self-similar section, flipped by 180°, passing the 0.05 ambiguity margin (the run
was wrong by up to 18 m for 4 s until the next search). Now a match far (> 0.5 m or > 10°) from
the current estimate is held, a second search follows 10 scans later, and the correction is
applied only if the second result agrees with the first carried forward by the local motion in
between (within 0.5 m / 10°). Held-out localization (`sim_val`, both tracks, n = 30):

| variant | ATE m | p95 m | max m | runs err > 0.5 m |
|---|---|---|---|---|
| single search | 0.168 ± 0.21 | 0.412 ± 0.55 | 0.789 ± 1.2 | 1 / 30 |
| **two-step** | **0.060 ± 0.005** | **0.131 ± 0.014** | **0.184 ± 0.021** | **0 / 30** |

Cost: recovery from a real error takes two searches (0.47 s from a 2 m / 0.5 rad kidnap, §8.6).

### 8.5 Pose graph on a worker thread

The pose graph (constraint search, SPA every 3 nodes) moves to a thread; the front end publishes
`local_to_global × local` from the latest optimization (Cartographer's design). Bench at full
speed (≈10× real time, so the worker lags in data time; n = 12): p99 25.5 → 8.0 ms (Carto map),
31.0 → 6.7 ms (sim map); accuracy unchanged on the sim map (0.067 → 0.068 m) but worse on the
Carto map (0.027 → 0.082 m) because corrections arrive late in data time. **Real-time paced**
(`UR_SLAM_REALTIME=1`: scans fed at the data clock, as the node gets them; Carto map, n = 12):

| graph | ATE m | max m | latency mean / p99 / max ms |
|---|---|---|---|
| inline | 0.0268 ± 0.0019 | 0.0587 ± 0.0037 | 8.2 / 26.1 / 68 |
| **worker thread** | **0.0271 ± 0.0020** | **0.0591 ± 0.0037** | **3.5 / 7.4 / 17** |

Same accuracy, p99 latency below unicorn-pf's 8.3 ms. **Kept**; `slam_node` runs it by default
(`threaded_graph:=true`).

### 8.6 Stress (rcs-style perturbations) and kidnapping

`sim_stress`: f v0.8, held-out seeds 11–13, 3 s standstill, sim map. One perturbation per set on
top of the `real` profile. Final configuration vs unicorn-pf (stack pf.yaml):

| perturbation | system | n | ATE m (mean) | max m (worst run) | runs err > 0.5 m |
|---|---|---|---|---|---|
| 10 % beam dropouts | ours | 3 | 0.054 | 0.25 | 0 / 3 |
| 10 % beam dropouts | unicorn-pf | 3 | 0.071 | 0.32 | 0 / 3 |
| 5 % false short returns | ours | 3 | 0.074 | 0.31 | 0 / 3 |
| 5 % false short returns | unicorn-pf | 3 | 0.082 | 0.48 | 0 / 3 |
| range noise σ 3 cm | ours | 3 | 0.092 | 0.44 | 0 / 3 |
| range noise σ 3 cm | unicorn-pf | 3 | 0.081 | 0.43 | 0 / 3 |
| lidar at 20 Hz | ours | 3 | 0.093 | 0.47 | 0 / 3 |
| lidar at 20 Hz | unicorn-pf | 3 | 0.107 | 0.42 | 0 / 3 |

**Zero divergences** for ours under every perturbation (n = 12 runs). Kidnap (initial pose
2 m / 0.5 rad off, f v0.8 seeds 1–4): with relocalization recovered in 0.47 s in 4 / 4 runs (max
error afterwards 0.12–0.40 m); without it, never (mean ATE 6.0 m, worst 13.8 m).

### 8.7 Pose covariance export (`/tracked_pose/cov`, Odometry `pose.covariance`)

Model and the two measured parameters: PARAMS.md "Pose covariance". No consumer uses it yet:
unicorn-next does not read `pose.covariance` (checked), so the live runs below behave as v6.

**Raw Hessian is not usable.** Gauss-Newton covariance alone on `sim_hold/f_v0.8_s1`: mean NEES
51 (expected 2), 84 % of corner poses outside the 2σ ellipse. Split: lateral σ 2–3 mm vs lateral
error rms 7 cm (30× overconfident); along-track on straights σ 0.20 m vs error rms 0.03 m
(conservative, the growth term). Fix: the measured isotropic floor σ_floor = 0.035 m.

**Offline, held-out** (`sim_val`, seeds 6–10 × v0.5/0.8/1.0, final config; σ_floor fitted on
`sim_hold` seeds 1–4 only; NEES of the 2D position vs truth; straight = raceline |κ| < 0.1 1/m):

| track | n runs | mean NEES (run means, t-CI95) | outside 2σ (t-CI95) | straights: NEES / outside | corners: NEES / outside |
|---|---|---|---|---|---|
| expected if consistent | | 2 | 13.5 % | 2 / 13.5 % | 2 / 13.5 % |
| f | 15 | 1.47 ± 0.26 | 9.3 ± 2.5 % | 0.79 / 6.3 % (10 853 poses) | 1.85 / 11.5 % (22 061) |
| map_test | 15 | 1.83 ± 0.16 | 13.5 ± 2.0 % | 0.35 / 2.3 % (11 495) | 2.39 / 17.5 % (28 784) |

Straights are conservative (the along-track growth), corners on map_test slightly optimistic.

**Live closed loop** (v7: `ros/slam_live.sh slam 150`, SEED 1–5, f, unicorn-next driving on
`/slam/odom`, noisy wheel odometry; from the race start; `scripts/nees_live.py` on
`live_stream.csv`; run 2 excluded from the NEES row, see below):

| | n runs | mean NEES (t-CI95) | outside 2σ (t-CI95) |
|---|---|---|---|
| all | 4 | 2.32 ± 0.44 | 15.6 ± 0.9 % |
| straights | 4 | 1.92 ± 0.75 | 16.7 ± 10.9 % |
| corners | 4 | 2.52 ± 0.90 | 15.3 ± 4.5 % |

Consistent within the CI (mean NEES 2 is inside it; outside-2σ is 2 points above 13.5 %).

**Where the max error occurs** (every run: the same place):

| run | max err | s on raceline | kind (κ) | along / lateral | σ_along / σ_lat published there | NEES there |
|---|---|---|---|---|---|---|
| 1 | 0.64 m | 59.1 m | corner entry (0.11) | −0.63 / −0.11 m | 0.38 / 0.045 m | 19.4 |
| 3 | 0.45 m | 57.8 m | corner entry (0.14) | −0.45 / −0.06 m | 0.35 / 0.042 m | 7.1 |
| 4 | 0.49 m | 58.7 m | corner entry (0.12) | −0.47 / −0.16 m | 0.37 / 0.043 m | 20.1 |
| 5 | 0.41 m | 58.4 m | corner entry (0.12) | −0.34 / −0.22 m | 0.46 / 0.075 m | 8.6 |

It is the entry of the corner after the longest straight, the estimate is **behind** the truth
(along-track lag of 0.34–0.63 m), and it coincides with the along-track growth: σ_along there
is 0.35–0.46 m (the floor alone is 0.035 m), so the along error is 0.7–1.7 σ_along, i.e. flagged.
The lateral part at the same instant (0.06–0.22 m) is 1.4–3.7 σ_lat: **not** flagged, which is
what pushes NEES there to 7–20. So the driver can absorb the along-track part via loc_sigma, but
the lateral error at corner entry after the straight is under-covered: the next localization item.

**Run 2 (wall hit, excluded above; root cause of the sustained error in §8.8).** The car hit the wall at 12.4 s after the start, at
s ≈ 58.8 m: the same corner entry. Localization error at the hit was 0.24 m (max 0.29 m at
s = 48.5 m on the straight: along +0.24, lateral −0.16 m, σ_lat 0.043 m), sustained ≥ 0.21 m from
8.6 s on; lost detection fired from 7.4 s on (97 relocalization searches, every one returning
"Accepted" but not applied); the obstacle tracker reported obstacles in 2286 messages (0–6 in the
other runs). Not root-caused. The covariance change cannot be the cause (no consumer). Wall rate
over v6 + v7: 1/10 runs on `/slam/odom`. The candidate chain (sustained pose error → the scan
points do not match the map → phantom obstacles → evasion at corner entry) is a hypothesis to
test with the replay path, not a finding.

### 8.8 Relocalization: close results were discarded (fixed); along-track error is not a lag

**Bug (lead's question on §8.7 run 2).** "Accepted" in the log is the ambiguity gate's verdict.
`decide()` then classed every result within the confirm distance (0.5 m / 10°) of the pose at
the request as Confirm, which only reset the lost counter: the found pose was dropped. A
tracking error under 0.5 m could therefore never be corrected by relocalization, and the
lost alarm kept firing (v7 run 2: 97 searches, 0 applied; with the decision now logged, live
seed 2: every search "decision Confirm, offset 0.08–0.31 m").

**Fix, in two parts, each measured.** (a) `apply_close` (default on): a close result is applied
as a correction (search pose ∘ request⁻¹ ∘ now), as Apply already was; far results still need
the second agreeing search (§8.4). (b) The accepted branch-and-bound pose is refined against its
submap with the constraint builder's nonlinear matcher first (as Cartographer refines a fast-CSM
match). (a) alone injected the search's coarse yaw (+0.4…+2.7° offsets live) and made the
max error worse on the v9 live batch (3/5 runs, up to 0.81 m); (b) removes that.
A correction keeps the covariance's unobserved along-track distance (§8.7); an external
initial pose resets it. Covariance falls back to all frozen parts when the pose lies in none
of them (8 samples per run published σ = 100 m before).

Replay of recorded live bags (new replay path below), final config, mean / max position error:

| bag (odometry scale) | before (a)+(b) | after |
|---|---|---|
| v8 seed 1 (0.978) | 0.091 / 0.606 m | 0.074 / 0.327 m |
| v8 seed 2 (1.027) | 0.144 / 0.369 m | 0.094 / 0.251 m |
| v9 seed 4 (0.984) | 0.078 / 0.543 m | 0.064 / 0.321 m |

Held-out offline (`sim_val`, seeds 6–10 × 3 speeds, paired diff new − old, t-CI95, n = 15 per
track): f mean −0.002 ± 0.003, p95 −0.015 ± 0.027, max −0.028 ± 0.038 m; map_test mean
−0.004 ± 0.003, p95 −0.013 ± 0.008, max −0.012 ± 0.017 m (beyond the CI on mean and p95 on
map_test; no regression on f). Held-out NEES with the fix: f 1.08 ± 0.15, map_test 1.67 ± 0.14
(conservative on straights: 0.35 / 0.28; corners 1.52 / 2.23).

Live, f, SEED 1–5 each (same odometry noise per seed across batches):

| batch | config | wall hits | laps | mean err | p95 | max (mean of runs) | NEES (t-CI95) | outside 2σ |
|---|---|---|---|---|---|---|---|---|
| v7 | before | 1 / 5 | 24 | 0.078 ± 0.047 | 0.267 ± 0.047 | 0.456 ± 0.162 | 2.32 ± 0.44 (4 runs) | 15.6 % |
| v9 | (a) only | 0 / 5 | 31 | 0.059 ± 0.008 | 0.214 ± 0.074 | 0.548 ± 0.225 | ≈ 4.0 | 19.8 % |
| v10 | (a)+(b) final | 1 / 5 | 27 | 0.055 ± 0.006 | 0.221 ± 0.070 | 0.415 ± 0.083 | 1.96 ± 0.22 | 13.0 ± 1.2 % |
| v10 | truth pose (driver's own rate) | 0 / 5 | 30 | – | – | – | – | – |

Lap time: v10 slam 15.32 ± 0.25 s, truth 15.03 ± 0.05 s. Wall hits on `/slam/odom`: 2 / 22
runs over v6–v10, on the truth pose 0 / 5 (v10); n is too small to separate rates, but every
hit so far is on the SLAM pose.

v10 live NEES split: straights 1.68 ± 0.37 (12.8 % outside), corners 2.07 ± 0.19 (12.9 %):
consistent. **Wall counting:** `run_scenario.py` keeps only the first 40 events and every
complete run reaches 40, so a late wall hit is not in `scenario.json`. Wall hits are now counted
from the truth stream (speed > 2 m/s to 0 within one sample, as the gym stops the car on
contact): v6 0/5, v7 1/5, v8 0/2, v9 0/5, v10 1/5. Only v10 run 2 was hidden by the cap.
v10 run 2: hit at s = 76.9 m, 57.8 s in, localization error 0.10–0.13 m and < 0.8° in the
0.8 s before: not a localization failure on its face; compare with the truth-driven rate above.

**(1) Along-track error is not a time lag.** (a) The run-mean along-track error follows the
sampled odometry scale (0.978 / 0.984 / 0.984 → −0.08 / −0.07 / −0.06 m; 1.027 / 1.007 →
+0.10 / −0.00 m, v7). (b) Along error / speed is not constant (per-run median −8…+19 ms,
varying with speed within a run). (c) receive − stamp: 0.7 ms for `/slam/odom`, 0.2 ms for
truth; live scans have `time_increment = 0` and the gym stamps scan and odometry at the same
tick. Odometry distance over the long straight (s 35–57) equals truth × scale to 0.1 %
(v10 seeds 2, 5). The error grows over the straight (along-track unobserved), drops at the corner,
and the offline replay of the bag reproduces the live output (same profile), so it is
algorithmic, not timing: local SLAM corrects part of the scale (seed 2: path ratio 1.005–1.016
vs odometry 1.027), the frozen map more (0.988–1.007). Residual: the per-run max is still
behind the truth (−0.33…−0.45 m) at s ≈ 46–55 in all v10 runs, including scale > 1 seeds,
on single passes; not explained yet.

**Lateral at the max (v10):** at corner entry (s ≈ 54, κ 0.11–0.13) the lateral error is
+0.20 m against σ_lat 0.037–0.040 m (NEES 25–33 at that instant); the along part is
1.3–2.4 σ_along. Lateral under-coverage at corner entry remains: the next item.

**Replay path (new).** `BAG=1 ros/slam_live.sh ...` records an uncompressed MCAP (`/scan`,
odometry, truth, outputs); `slam-bench import-bag --truth /car_state/odom` makes a .usds with
ground truth; every bench mode runs on it. Building it found two bugs in our tooling: the MCAP
reader read chunks last-in-first-out, so messages in chunks before their channel record were
dropped (32 of 6297 scans; the unit test had one chunk; now read in file order, tests for chunk
order and a truncated file), and the recorder ignored SIGINT (background job of a
non-interactive shell) so bags had no footer (now SIGTERM).

### 8.9 Correction steps the driver receives (`apply_close` safety check)

Step = change of the published `/slam/odom` error between consecutive samples at an applied
correction (random 1 s windows without a correction: median 0.004 m, p90 0.013 m, yaw p90 0.26°).
Live, f, seeds 1–5:

| batch | applied | per lap | step xy median / p90 / max | ≥ 0.2 m | yaw step median / p90 / max | where |
|---|---|---|---|---|---|---|
| v9 (no refinement) | 89 | 2.9 | 0.17 / 0.31 / 0.62 m | 39 | 1.2 / 2.8 / 6.0° | s 30–60: 84 / 89 |
| v10 (final) | 76 | 2.8 | 0.17 / 0.24 / 0.41 m | 20 | 1.0 / 3.0 / 5.6° | s 30–60: 72 / 76 (31 straight, 45 corner) |

Search offsets logged for the v10 corrections: xy median 0.12, p90 0.29, max 0.45 m; yaw median
1.4°, max 4.5° (the tracking yaw error just before a correction: median 1.2°, p90 2.4°). All are
on the long straight and the corner after it, where the along-track direction is unobserved
(§8.7, §8.8): the lost alarm fires there.

**Wrong close matches.** A wrong place on this track would be ≥ 1 m away (the self-similar
alternatives are separated by the ambiguity check at 1 m / 30°). Counterfactual on the replays
(async search with live latency: new bench switch `UR_SLAM_ASYNC_RELOC=1` with
`UR_SLAM_REALTIME=1`; v10 bags 1, 2, 4, 5; at the live correction instants, n = 62): mean error
over the next 1 s 0.138 m with `apply_close` vs 0.205 m without (paired −0.067 ± 0.020 m, better
in 50 / 62); max error over the next 1 s −0.087 ± 0.028 m (worse in 10 / 62, worst +0.15 m:
0.26 → 0.40 m). Max yaw error over the next 1 s is not improved (2.54° vs 2.42°): the
corrections fix position, not yaw. An instantaneous before/after reading on the live stream
(error 0.02 s before vs 0.2 s after the step: lower in 33 / 76) is not a valid test (it ignores
how the error would have evolved without the correction) and is superseded by the
counterfactual.

**Driver reaction.** Wall hits within 1 s after a correction: 0 / 89 (v9), 0 / 76 (v10); the
v10 run-2 hit (s = 76.9 m) had no correction in the 1 s before it. Safety-filter (FILTER)
entries within 1 s after a correction, only where `scenario.json` still has transitions (first
60): v9 14 / 44 (32 %) vs 18 % of random 1 s windows; v10 7 / 39 (18 %) vs 17 %. With the
refinement, at the base rate (n small: 95 % binomial interval for 7 / 39 is 8–33 %).

**Ramp: not implemented.** About a quarter of the v10 steps are ≥ 0.2 m, but the measured driver
reaction is at the base rate and each step moves the pose toward the truth on average; a ramp
would hold the published pose where it is known to be worse for longer. If racing-next's
pose_jump cell or a larger batch shows a reaction, an output-only ramp (the internal estimate
jumps, `/slam/odom` blends over the scans the correction spans) is the change to make.

Also checked and not kept: taking the async correction against the graph's current estimate of
the request scan instead of the pose reported then (the graph can move it during the ~0.4 s
search): no measurable difference on 4 bags (mean error within ±0.007 m, max mixed); reverted.
Kept: a search requested before an external initial pose is dropped (its local frame no
longer exists).

### 8.10 Wall hits, the published speed, and three tracking bugs behind the per-lap corrections

**Truth-driven baseline (lead's request), 20 runs, seeds 1–20, uncapped events:** 0 wall hits
(stop signature and events agree), 120 laps, lap 15.05 s, speed 4.93 ± 0.05 m/s. On `/slam/odom`:
2 / 22 runs over v6–v10 (Fisher one-sided p ≈ 0.27: rates not separable at this n).

**Published speed bias → driver over-speed (causal).** `/slam/odom` twist.linear.x was the raw
wheel-odometry speed: published / true = the injected scale exactly (0.977 … 1.027). unicorn-next's
true speed follows it, amplified ≈ 2.5–3× (seeds ≈ 0.98: 4.70–4.79 m/s; 1.007: 4.96–5.03;
1.027: 5.28–5.36; truth 4.94). A/B on seed 2 with the same noise stream, only the scale overridden
(`UR_SLAM_ODOM_SCALE`), n = 4 each: scale 1.0 → 4.87 ± 0.03 m/s, lap 15.15 s, 92 safety-filter
overrides / run, 0 / 4 hits; 1.0274 → 5.17 ± 0.30 m/s, 14.08 s, 162, 1 / 4. The amplification is
strongest at the launch. *Corrected:* the first version of this paragraph divided by the stack's
raceline profile (`global_waypoints.json` vx_mps); unicorn-next drives its own line and profile
(dumped with `NEXT_DUMP_LINE`, `live/next_line_dump/next_line.csv`), which is faster, so the
"1.26–1.43 × over plan" on the truth pose only said that next is faster than the stack there.
Against next's own profile (max over the first 20 m of v_true / profile speed at the nearest
point, racing-next's definition): truth pose 1.01–1.17 (median 1.06, 20 runs), seed 2 at scale 1.0
1.04–1.14 (n = 4), seed 2 at 1.027 1.14–1.53 (median 1.42, n = 13); first corner (s 13–16):
0.97–1.12, 0.93–1.14, 1.12–1.61. The relative effect of the scale is what stands. Hits there:
v11 2 / 3, v12 1 / 3 (4.7–4.8 s after the start, s ≈ 15.4). The v10 run-2 hit (s = 76.9, lap 4):
speed / next's profile over s 72–77 was 0.99 for seed 2 vs 0.90 truth and 0.87 other seeds, and
up to 1.31 in the 0.8 s before the hit; the pose was right (perceived d within 0.04 m of the true
d over the 3.4 s before). The v7 run-2 hit was the
§8.8 relocalization bug (sustained 0.2 m error), not speed. **Driver-side** (racing-next): why a
+2.7 % measured speed gives +7 % actual speed and +40 % at the first corner. Bags with driver
topics: `live/v11_s2hi_{1,3}/bag`, `live/ab_s2_hi_3/bag`.

**SLAM side: odometry scale from the frozen map** (`odom_scale_from_map`, default on; PARAMS.md).
Estimate within 0.6 % of the injected scale (held-out, n = 30); published / true speed 1.000 once
it has a window (≈ 5–10 s after the start: too late for the launch, which needs the calibrated
scale on the car). Held-out: f mean −0.002 ± 0.001, max −0.009 ± 0.008; map_test mean
−0.006 ± 0.003 m; no regression. First version summed |Δodometry|, which counted standstill speed
noise as distance (first window 0.88 instead of 0.97) and broke the closed loop; signed now.

**Bug 1: graph-worker race.** On a tracking restart, nodes of the old trajectory still queued to
the graph worker overwrote the new local-to-map transform; under load the output was the old
transform ∘ the new local pose for up to ~0.3 s (replay: one 1.36 m spike). Fixed with a
generation counter (stale nodes dropped, transform written only for the current generation).

**Bug 2: re-anchoring lost the motion since the corrected scan.** A correction is the pose of an
earlier scan; tracking restarted from it at the next scan, so that interval's motion was lost
along the track: −0.10 m median per correction, always backward — the "max always behind at the
straight end" residual of §8.8 (corrections cluster at s 40–59). Fixed: the corrected pose is
carried to the first new scan by the odometry in between. Replays (async, live latency), paired
vs before bugs 1–2: v9 + v10 bags (n = 9) mean −0.020 ± 0.004 m, p95 −0.112 ± 0.025 m,
**corrections 118 → 66 (−44 %, −5.8 ± 2.5 per run)**; v11 bags (n = 5) vs their live output: mean
0.075 → 0.037 m, max 0.69 → 0.18 m. Held-out (synchronous path): no change.

**Bug 3: frozen output after a restart.** The output extrapolator is new after a restart and had
no odometry: `/slam/odom` stayed at the first new scan's pose until two odometry messages arrived.
Live, that scan's callback ran 90–139 ms late in 3 of 10 restarts (cause not found; processing is
3 ms), so the published pose lagged 0.5–0.85 m for ~0.1 s — the v12 live maxima, which replays
did not show because the bench scored scan-rate poses. Fixed: the restarted extrapolator is seeded
with the odometry already received. New bench switches: `UR_SLAM_OUTPUT_RATE=1` (score the
odometry-rate output as published) and `UR_SLAM_SCAN_DELAY_MS` (deliver scans late). Replay of
that bag at 90 ms delay: max 0.72 m without the seed (live: 0.85), 0.39 m with it (the rest is
ordinary drift, corrected).

Live so far (heavy bag recording), seeds 1–5:

| batch | fixes | hits | corrections / lap | mean | p95 | max (per run) |
|---|---|---|---|---|---|---|
| v10 | none of these | 1 / 5 | 2.81 | 0.055 | 0.221 | 0.33–0.50 (light bag) |
| v11 | scale, bug 1 | 0 / 5 | 2.17 | 0.059 | 0.240 | 0.40–0.82 |
| v12 | scale, bugs 1–2 | 0 / 5 | 1.77 | 0.054 | 0.177 ± 0.016 | 0.69–0.91 (bug 3) |
| v13 | scale, bugs 1–3 | 0 / 8 | 1.48 | 0.046 ± 0.005 | 0.113 ± 0.007 | 0.19–1.35 (graph jumps, §8.11) |

v13 (seeds 1–8): NEES 1.82 ± 0.42, 8.3 % outside 2σ (straights 1.66, corners 1.89); seed 2 at
scale 1.0274: 0 / 3 hits (the launch over-speed is driver-side and stochastic: v11 2 / 3, v12 1 / 3).
Without bag recording (2 runs): mean 0.038–0.042, p95 0.096–0.112, max 0.21–0.31 m (§8.11).

### 8.11 Late scans, a rejected keep-check, the remaining graph jumps, and the speed-loop fit

**Late scan callbacks are the bag recorder.** Per-scan diagnostics in slam_node (receive vs
stamp, callbacks run since the previous scan, graph lock wait, `/slam/scan_lag_ms`): in the late
episodes the node was idle (≈ 3 ms of callbacks in a 160 ms gap, 13 odometry messages delivered
on time, lock wait 0) and then 4–5 queued scans arrived 2 ms apart. With `BAG=1` (recorder on
`/scan` and 15 other topics): 230–270 scans > 50 ms late per run, p99 lag 80–113 ms; without the
recorder: 0 late scans, p99 ≈ 1 ms. So it is the test harness's extra subscriber on the large
`/scan` messages, not the node; REAL_CAR.md notes it for recording on the car. v12/v13 live maxima
with bags are therefore partly harness-induced; bugs 2–3 (§8.10) made the node robust to it.

**Rejected: keep the current estimate when it scores as well.** To stop wrong far matches, the
search also scored the (refined) current estimate and kept tracking unless the result beat it by
the ambiguity margin. Replay of the 8 v13 bags, paired: mean +0.014 ± 0.002 m, p95
+0.071 ± 0.021 m (worse), corrections 59 → 48. The refinement moves a drifted estimate onto the
right place, so it scores as well and real corrections were suppressed (8–12 per run). Off
(`keep_check`, diagnostic switch). The unrefined current pose scores 0.15–0.24 against 0.82–0.86
for the result at 0.04–0.09 m offsets: a 5 cm error is enough to lose most of the overlap with
one-cell walls, which is why the lost alarm fires on small errors.

**Graph jumps at s 63–65 (root cause and fix: §8.12).** In 2–3 of 8 replays per configuration the map pose jumps
+0.8…+1.15 m along the track at s 63–65 (just after the corner exit) and back within 0.2–0.5 s,
without a relocalization event (one live case followed a two-step-verified far match at 0.6 m,
which the graph then overshot). Most likely a frozen-map constraint matched to an along-track
look-alike; not root-caused.

**FILTER after corrections, full transitions (v13, n = 69 corrections):** 30.4 ± 10.9 % within
1 s after a correction vs 17.6 % of random 1 s windows (n = 4000). *Superseded (§8.13): against
windows at the same track positions the rate after corrections is not elevated (location
confound).* The output-only ramp of §8.9 is the documented fallback;
fewer corrections (1.48 / lap vs 2.81 in v10) already reduce the exposure.

**Speed-loop fit for racing-next (v11 bags, `/car_state/odom` v_true vs `/vesc/ackermann_cmd`):**
best correlation at 12.5 ms command lag: kp_acc 4.15 1/s (r 0.91), kp_brake 16.9 1/s (r 0.90);
at 25 ms 4.35 / 20.3 (sim law 4.76 / 19); ≈ 5.4 m/s² accelerating is the platform limit, the
≈ 5.3 m/s² braking is next's own planned deceleration (racing-next), not a platform cap.
v / v_plan against next's own profile (§8.10, corrected): truth 1.01–1.17 over the first 20 m
(the version against the stack's profile, 1.31–1.45, was the wrong reference). Profile lap time
from the dumped line (Σ ds / v): 13.63 s; racing-next quotes 15.49 s (presumably with the
acceleration limits).



### 8.12 The 1.3 m along-track jumps at s 61–67 (root cause and fix)

**Diagnostics** (`UR_SLAM_GRAPH_LOG`: per frozen-map constraint its score, how far it moves the
node, the along-track score profile of the match at ±1.5 m; per optimization the active nodes
and inter-constraint edges). Every jump follows the same sequence:
1. a relocalization correction restarts the trajectory ≈ 0.7 s earlier, so the new graph has
   2–9 inter constraints (a mature one: median 49 over 204 nodes);
2. the car enters the straight at s 61–67 (sim map x ≈ −1, y 7–12), whose along-track profile
   is nearly flat (0.5–0.7 across ±1.5 m);
3. 2–3 consecutive constraints (scores 0.68–0.71; typical 0.75–0.81) match a look-alike 1.4–1.9 m
   *ahead*; their local profile is a sharp false peak (0.70 vs 0.3–0.5 at ±0.3 m);
4. in a graph that small they are the majority, so the Huber loss (weighted residual, scale 10,
   Ceres convention — checked) cannot reject them; the next good constraints pull the pose
   back 1.2–1.4 m within 0.2–0.5 s.

**Same section in the real map.** New `slam-bench selfsim`: a 270° scan ray-cast at each pose
is scored at along-track shifts of ±1.5 m. Sim map at the raceline poses vs the stack's real
`f.pbstream` at its own trajectory nodes (aligned to the raceline by ICP, median 0.5 m, so s is
approximate): the section ranking agrees (Spearman ρ 0.60, p 0.01, 20 sections) and the real
map's most self-similar sections are s 40–52 and 60–68. Absolute ratios are not comparable
(probabilistic real grid vs binary sim map). A direct image registration of `f.pgm` to `f.png`
failed (63–74 % wall agreement) and is not used.

**Tried and rejected** (replays of the 8 v13 bags, async, live latency, output-rate scoring):
- *3σ along-track gate with the published σ_along:* neutral (mean +0.000 ± 0.001, p95
  +0.001 ± 0.003, jumps unchanged): on the straight σ_along was 0.35–0.54 m (growth with
  σ_scale = 0.017), so 3σ passed the 1.2–1.4 m moves (logged per decision).
- *Constraints weighted by their own translation information (anisotropic SPA residual,
  S = (I/λmax)^½):* worse (jumps in 3 / 8 vs 0 / 8, max +0.455 ± 0.461 m): the false peaks are
  locally sharp, so their along-track information is high. Removed.
- *Unconditional gate with the calibrated σ (below):* 0 / 17 runs with jumps, but map_test
  held-out p95 +0.055 ± 0.016, max +0.104 ± 0.028 m: it rejected 13–136 needed constraints per
  run on map_test's long unobserved stretches.

**Kept: post-calibration scale σ + a gate on young trajectories only.**
(a) Once the map-derived scale estimate has data, the covariance's along-track growth uses
max(measured residual 0.005, its standard error) instead of σ_scale = 0.017 (held-out residual of
the estimate: mean 0.0034–0.0046, max 0.0062). This only changes the published covariance
(estimates identical; map_test NEES 1.57 → 1.85).
(b) A frozen-map constraint that moves a node more than 3σ_along along the track is rejected
while the trajectory is *young*: from a relocalization restart until it has driven one scale
window (12 m, PARAMS.md) and the map has observed the along-track direction since. (Gating only
until the next along-observed scan let one jump through: the restart was at a corner.)

| check | before | after |
|---|---|---|
| replays, runs with a jump (bags 1, 3, 4 × 3 reps + all 8) | 6 / 17 | 0 / 14 (Fisher p ≈ 0.016) |
| replays, max per run | 0.12–1.23 m | 0.12–0.21 m |
| held-out f (n = 15): mean / p95 / max, paired | | +0.000 / −0.000 / +0.000 m |
| held-out map_test (n = 15): mean / p95 / max, paired | | +0.001 ± 0.001 / +0.003 ± 0.004 / +0.004 ± 0.007 m |
| held-out NEES f / map_test | 0.91 / 1.57 | 1.03 / 1.93 |

Jump positions for racing-next: s 61–67 (stack raceline `global_waypoints.json` iqp s; the car
starts at s ≈ 77): v13 live runs 1 and 4, replays of runs 1, 3, 4.

### 8.13 Output-only ramp (A/B, rejected) and the FILTER-after-correction rate

Ramp (`output_ramp`, slam_node `output_ramp:=true`): the estimate jumps at a correction, the
published `/slam/odom` keeps the offset (old − new) and blends it out over
T = scan period × ⌈|Δ| / σ_floor⌉ (each published step per scan within the measured position
noise). Live A/B, final config (scale, bugs 1–3, young-trajectory gate), no bag recording,
seeds 1–8 each, interleaved:

| arm | hits | laps | corrections / lap | mean | p95 | max (mean of runs) | NEES | FILTER ≤ 1 s after a correction |
|---|---|---|---|---|---|---|---|---|
| off | 0 / 8 | 48 | 1.54 | 0.038 ± 0.002 | 0.096 ± 0.008 | 0.209 ± 0.037 (0.16–0.30) | 1.43 ± 0.09, 7.4 % out | 20 / 72 = 27.8 % |
| ramp | 0 / 8 | 48 | 1.67 | 0.039 ± 0.002 | 0.102 ± 0.007 | 0.245 ± 0.065 | 1.49 ± 0.16 | 22 / 78 = 28.2 % |

FILTER does not drop (two-proportion z = −0.06) and p95 is not better: **rejected** (switch kept,
default off). **The elevated FILTER rate after corrections was a location confound:** corrections
cluster at s 32–61 (median 43, the straight before the corner), and random 1 s windows at
s 38–62 *without* a correction show 30.1 % (off, n = 1220) and 32.4 % (ramp, n = 991) — at or
above the rate after corrections. The §8.11 comparison against windows anywhere on the lap
(17.6 %) was the wrong baseline; the corrections themselves do not trigger the filter.

The final configuration live (off arm): no 1.3 m jumps (max 0.16–0.30 m), mean 0.038 m, p95
0.096 m, 0 / 8 wall hits, lap 15.09 s (truth-pose driving: 15.05 s, 20 runs).

### 8.14 The along-track jumps on map f's top straight and left-straight entry (root cause and fix, 2026-11-15)

**Root cause.** `max_constraint_distance` (15 m, Cartographer) is the distance from a node to the
submap's origin. A frozen map loaded from a ROS map `.yaml` (`FrozenMap::from_grid`) is a single
submap whose origin is the map frame's origin, so the gate measured every scan's distance from
(0, 0): no scan farther than 15 m from it ever got a frozen-map constraint. On map `f` that is
41 % of the raceline (s 25.7–57.6: S entry, right hairpin, top straight, up to the left
straight's entry), in every `f` run so far, Rust gym and Isaac. Candidate log (new diagnostic
`UR_SLAM_CAND_LOG`, 5 Isaac runs): all 714 top-straight and 2,236 other far candidates were
dropped by this gate; 57–91 % of them would have scored ≥ 0.6.

**How it jumps** (12 Isaac bags replayed with `UR_SLAM_OPT_LOG`, 20 jumps, all explained). The
loop-closure residuals (Huber 10 at weight 1.1e4) are linear beyond 0.9 mm, so the frozen-map
constraints vote like a median. (i) About 4 s into the gated stretch the trimmer (3 submaps)
drops the nodes that carried the good constraints; the 1–3 left were made at the S entry, where
Isaac-world matches are about 1 m off, and the next optimization follows them: the published pose
moves 0.56–1.12 m (7 jumps, top straight). (ii) At re-entry the first new constraints on the
self-similar left straight (look-alikes about 1 m ahead) outvote the 0–3 old ones (13 jumps).
Diagnostic: keeping 6 submaps instead of 3 leaves 1 of 10 jumps.

**Fix.** `LocalizerOptions::ros_map_distance_gate` (slam_node parameter `ros_map_distance_gate`),
default false: the distance gate does not apply to a ROS-map frozen map
(`PoseGraphOptions::frozen_distance_gate`; the 2 m search window still bounds every match).
`.pbstream` maps and mapping are unchanged; true reproduces the old behaviour bit for bit.

| check | old | fixed |
|---|---|---|
| Isaac live, default configuration, 4 + 4 runs: tracking jumps / position p95 | 8 / 1.11–2.27 m | 0 / 0.06–0.15 m |
| Isaac replays of the same bags, graph jumps: default (12) / real-car copy (11) | 20 / 11 | 0 / 0 |
| real data, 38 runs, `slam_real_car.yaml`: median / p95 / time lost | 0.037 / 0.098 m / 0.54 % | 0.035 / 0.093 m / 0.59 % |
| held-out sim, f (n = 15), paired fixed − old: mean / p95 / max | | −0.005 ± 0.002 / −0.015 ± 0.007 / −0.029 ± 0.011 m |
| held-out sim, map_test (n = 15) | | −0.001 ± 0.002 / −0.006 ± 0.008 / −0.006 ± 0.012 m |

The real-data lost time is one high-grip donut run, lost with either setting (a front-end
failure). Remaining, not this cause: relocalizations confirmed onto a left-straight look-alike
by the two-step check (1 live run, 1 replay, ~3 m); with the real-car configuration in Isaac, front-end
drift while the slip gate is closed and jumps of young trajectories after relocalization
restarts. Results: `/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-15-slam-jumps/`.

## 9. Not done / open

- **Public logs not root-caused** (§6): on aces under both configs and on intel with the stack
  config, ours holds and Cartographer does not, with matching components; the difference is in
  how odometry reaches the extrapolator. Until explained, no public-log claim.
- **Gravity alignment: ported 2026-11-16, off by default** (§2.1): `imu_tracker.rs` ports
  Cartographer's `ImuTracker` (gyro yaw rate + accelerometer, `imu_gravity_time_constant` 10 s);
  `LocalOptions::gravity` rotates each scan by its tilt and crops to [−0.8, 2] m (slam_node
  `gravity_alignment`, bench `UR_SLAM_GRAVITY=1`; `.usds` has no z acceleration, 9.80665 is used).
  gl5 real bags, slam-bench mapping, aligned ATE off → on: with odometry 4.31 → 4.15 cm (map bag),
  15.42 → 15.43 cm (fast bag); without odometry 2.69 → 2.58 / 4.70 → 4.54 cm; localization on
  fast (own map, odometry) 14.84 → 14.84 cm. Not re-run on the §2.1 sim launches.
- **Mapping output (2026-11-16)**: slam_node `/slam/write_map` and `slam-bench run --write-map`
  now also write `.pbstream` (Cartographer format v2, `io/pbstream.rs`: submaps with global poses,
  nodes with clouds, constraints); `map_path` / `--map` load it (one probability submap per
  finished submap). Round trip tested (`tests/map_persistence.rs`). Cartographer loads it:
  `cartographer_pbstream_to_ros_map` (99.9 % of its occupied cells within 1 cell of ours) and
  `cartographer_node -load_frozen_state` (29 submaps, trajectory frozen); Cartographer localizing
  live on the fast bag with a Rust-written map: ATE 5.4 cm (on its own map 5.0 / 7.5 cm).
  Offline (slam-bench, odometry, fast bag, own map): `.pbstream` 14.8 cm, `.pgm/.yaml` 17.7 cm,
  Cartographer's `.pbstream` 14.5 cm (without odometry 9.4 / 8.7 / 9.1 cm): the single-grid map is
  not consistently worse offline. Live (slam_node 79504b34, gl5 real-car config, fast bag, 1×,
  one run each): our `.pbstream` 6.9 cm, our `.pgm/.yaml` 12.3 cm (earlier runs 18.8 / 28.9 cm
  were started from an initial pose in the trajectory-CSV frame, 0.19 m from the map frame),
  Cartographer's `.pbstream` 6.5 / 8.6 cm.
- **Mapping graph on a worker thread (2026-11-16)**: as in localization (§8.5); slam_node default
  (`threaded_graph`), inline in slam-bench (`UR_SLAM_THREADED=1` for the worker). The worker adds
  nodes in order, so the final map is the inline one (same constraint counts). Live gl5 map bag at
  1×, 4 cores: scan latency max 10 ms (inline: 532 ms on an idle machine, 1.2–1.4 s under load),
  live-pose ATE 5.4 cm, final map 4.4 cm (offline 4.3 cm), worker queue ≤ 15 nodes, longest
  worker step 368 ms.
- **Covariance export** (along-track σ from the odometry scale and the scan's information) for the
  driver's `loc_sigma`: proposed to the lead, not implemented until the interface is agreed.
- slam_toolbox localization mode and CARMEN logs not run; Cartographer with per-log tuned
  configurations (as in its publications) not reproduced.
- No real-car log yet: no real-car number is claimed. The MCAP reader (`import-bag`) is ready
  for one (REAL_CAR.md).
- Pitwall SLAM telemetry: not started (to be agreed with the lead first).
- Frozen nodes are not matched against new submaps in localization (documented in
  `graph/pose_graph.rs`).
- The two-step relocalization check can confirm a consistent along-track look-alike (map `f`'s
  left straight, ~3 m, §8.14); in the Isaac world, frozen-map matches at map `f`'s S entry are
  about 1 m off (cause not investigated).
