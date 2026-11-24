# unicorn-slam — code survey: Cartographer 2D and slam_toolbox

Status: phase 0 notes (2026-11-10). Sources read:
- Cartographer 2.0.9004 (ROS 2 port, Apache-2.0), vendored at
  `unicorn-racing-stack/state_estimation/cartographer/` (+ `cartographer_ros/` 2.0.9003). Read only.
- slam_toolbox `HEAD` of `github.com/SteveMacenski/slam_toolbox` (shallow clone outside the repo,
  LGPL-2.1, includes `lib/karto_sdk`). **Read for ideas only; no code is translated.** Ideas
  taken from it are implemented from the papers: Olson 2009 (real-time correlative scan
  matching, multi-resolution), Konolige et al. 2010 (sparse pose adjustment).

Ported Cartographer code in `crates/unicorn-slam` carries the header
`Ported from Cartographer (Apache-2.0), Copyright 2016 The Cartographer Authors`.

## 1. Cartographer 2D data flow (what the stack runs)

```
/scan ──► SensorBridge: LaserScan → TimedPointCloud, split into
          num_subdivisions_per_laser_scan = 10 pieces (per-point time ≤ 0)
/imu  ──► PoseExtrapolator (ImuTracker: gyro integration + gravity, τ = 10 s)
          │
LocalTrajectoryBuilder2D::AddRangeData
  1. per point: pose = extrapolator.ExtrapolatePose(t_point)   (motion unwarping)
  2. range filter [min_range, max_range]; beyond max → "miss" at missing_data_ray_length
  3. accumulate num_accumulated_range_data = 10 pieces  (→ one full scan per match)
  4. gravity align, crop z, VoxelFilter(0.025 m)          (returns and misses)
  5. AdaptiveVoxelFilter(max_length 0.5, min_points 200)  → point cloud for matching
  6. ScanMatch against active_submaps.front() (the OLDER of the two active submaps):
       a. RealTimeCorrelativeScanMatcher (exhaustive, window ±0.1 m, ±20°),
          score = mean P(hit) × exp(-(w_t‖t‖ + w_r|θ|)²), w = 0.1
       b. CeresScanMatcher2D: residuals = occupied_space_weight/√N · bicubic(cost grid),
          translation prior to the *prediction* (not the CSM result!), rotation prior to the
          CSM angle; DENSE_QR, ≤ 20 iterations
  7. extrapolator.AddPose(result)
  8. MotionFilter (0.2 m, 0.1° [stack], 5 s): if similar → not inserted, no node
  9. ActiveSubmaps2D::InsertRangeData: 2 overlapping submaps, each gets num_range_data (90)
     inserts in the "new" phase and 90 more as the older one; at 180 it is Finished
     (cropped to its known cells) and a new one starts.
PoseGraph2D (background, num_background_threads)
  - INTRA_SUBMAP constraint node→each insertion submap (weights 5e2 / 1.6e3)
  - for each node × finished submap: constraint_builder.MaybeAddConstraint
      if ‖initial relative pose‖ ≤ 15 m and per-submap sampler(0.3) pulses:
      FastCorrelativeScanMatcher2D (branch & bound, depth 7, window 1.5 m [stack] / ±30°),
      accept if score > min_score (0.6 [stack]), refine with Ceres (weights 20/10/1),
      INTER_SUBMAP constraint with weights 1.1e4 / 1e5 and Huber(10).
  - every optimize_every_n_nodes (100 [stack]) nodes: OptimizationProblem2D::Solve:
      SPA residuals (2D relative pose error in the start frame), consecutive local-SLAM
      residuals (1e5/1e5), odometry residuals (weights 0 [stack] → off), first submap fixed,
      frozen trajectories fixed; Ceres sparse normal Cholesky, ≤ 50 iterations.
  - pure localization: frozen trajectory loaded from .pbstream, new trajectory trimmed to
    3 submaps; optimize every 3 nodes; global (full-submap) search disabled (ratio 0) because
    on the self-similar track it teleports.
```

### 1.1 Probability grid details (exact port targets)
- Cells store **correspondence cost** (1 − P) as uint16: value 0 = unknown, 1..32767 maps
  linearly to [0.1, 0.9]; `kUpdateMarker = 1<<15` marks a cell already updated in this insert.
- Hit/miss updates are odds-multiplication lookup tables (32768 entries), hit 0.55, miss 0.49.
- Insertion: grid grows by doubling until the bounding box of origin/returns/misses fits;
  hits are applied first (cell gets the marker), then each ray from origin to hit is
  traversed at `kSubpixelScale = 1000` by `RayToPixelMask`; the end cell already carries the
  marker so a hit cell never gets the miss update in the same insert.
- `MapLimits::GetCellIndex`: `(round((max.y − y)/r − 0.5), round((max.x − x)/r − 0.5))` — note
  the x/y swap and the flipped axes; candidate offsets map back with `x = −y_off·r, y = −x_off·r`.
- New submap grid: 100×100 cells centred on the origin; `Finish()` crops to known cells.

### 1.2 Scan matchers
- **Search parameters** (shared): angular step = 0.999·acos(1 − r²/(2·d_max²)) with
  d_max = max point range (≥ 3r); windows rounded up to whole steps/cells.
- **Real-time CSM** (local): exhaustive over all (θ, x, y); P(hit) averaged; Gaussian-like
  penalty on the offset. With r = 0.05 m and d_max ≈ 10 m the angular step is 0.29° →
  ±20° = 139 rotations × 9×9 offsets ≈ 11 k candidates per scan.
- **Fast CSM** (loop closure): precomputation grids of width 2^i (sliding-window max over
  1 − cost, quantised to uint8), branch and bound depth-first on sorted candidates, pruning
  on `score ≤ best`. Exact (no false negatives) because each level is an upper bound.
- **Ceres matcher**: three residual blocks; the occupied-space residual is the bicubic
  (Catmull-Rom, Ceres `BiCubicInterpolator`) interpolated correspondence cost, out-of-grid
  = 0.9. We replace Ceres by our own Gauss–Newton/LM on the same residuals (3 parameters,
  normal equations 3×3).

### 1.3 Pose extrapolator (2D-relevant part)
- Constant-velocity from the pose queue (`pose_queue_duration` 1 ms → effectively the last
  two poses), angular velocity from IMU gyro when present, else from poses or odometry.
- Gravity alignment matters only for 3D/tilt; in 2D with a horizontal lidar it reduces to
  yaw. Our port keeps yaw from the gyro and translation from pose differencing or odometry.

### 1.4 What the stack's settings imply
- `num_accumulated_range_data = 10` with 10 subdivisions → matching once per full scan,
  but every point is unwarped with the extrapolated pose (important at 8+ m/s: one 25 ms
  scan at 8 m/s spans 0.2 m).
- `motion_filter.max_angle = 0.1°` → nearly every scan becomes a node (graph is dense).
- `rotation_weight = 0.1` in localization (vs 40 in mapping): the Ceres matcher may rotate
  freely; heading comes from the scan.
- `odometry_*_weight = 0`: wheel odometry plays no role in the graph.
- `global_sampling_ratio = 0`: no global relocalization; after a teleport/kidnap the
  localizer cannot recover by itself (motivation for phase 5's ambiguity-checked relocalizer).

## 2. slam_toolbox / Karto (ideas only, LGPL-2.1)

| Idea | Where it shows up | How we use it (from the papers / our own design) |
|---|---|---|
| Multi-resolution correlative matching on a *smeared* likelihood grid (Gaussian kernel around hits, `smear_deviation` 0.1 m), coarse ±0.5 m / ±20° then fine angle refinement | `ScanMatcher::MatchScan` | Olson 2009: score grid = blurred occupancy; we use Cartographer's precomputation-grid B&B instead, and use the smeared idea only for covariance |
| Covariance of a match from the response surface (weighted spread of near-best candidates) | `ComputePositionalCovariance`, `ComputeAngularCovariance` | Olson 2009 §IV: Σ from the second moment of the score over the search window; fed to the EKF in phase 7 |
| Loop closure on a **chain** of scans (≥ `loop_match_minimum_chain_size` 10) not in the recent chain, coarse response ≥ 0.35 & variance ≤ 3.0, then fine ≥ 0.45 | `MapperGraph::TryCloseLoop` | gives a two-threshold acceptance (score + covariance) we evaluate as an alternative to Cartographer's single `min_score` |
| SPA with sparse Cholesky (Ceres in slam_toolbox) | `solvers/ceres_solver.cpp` | Konolige 2010: Levenberg–Marquardt on the 3N×3N block-sparse normal equations; our own solver |
| Localization mode: rolling buffer of the last `scan_buffer_size` scans attached to a deserialized graph, old ones removed | `LocalizationSlamToolbox` | phase 7 candidate "rolling-buffer localization" |
| Scan barycenter / min travel distance 0.5 m, heading 0.5 rad for node creation | `Mapper::HasMovedEnough` | contrasts with the stack's 0.1° motion filter; motion-filter thresholds are derived in PARAMS.md |

## 3. Port plan to Rust modules (crate `unicorn-slam`, Apache-2.0)

| Rust module | Ported from | Notes |
|---|---|---|
| `geometry` | `transform/rigid_transform.h` (2D part) | `Pose2` (x, y, θ) with compose/inverse |
| `probability` | `mapping/probability_values.{h,cc}` | identical tables (f32, same rounding) |
| `grid` | `mapping/2d/{map_limits.h, grid_2d.cc, probability_grid.cc}` | growth, crop, known box |
| `ray_mask` | `mapping/internal/2d/ray_to_pixel_mask.cc` | integer exact |
| `inserter` | `mapping/2d/probability_grid_range_data_inserter_2d.cc` | |
| `voxel` | `sensor/internal/voxel_filter.cc` | `minstd_rand0` + libstdc++ `uniform_int_distribution` reproduced so selections match |
| `submap` | `mapping/2d/submap_2d.cc` | `ActiveSubmaps2D` |
| `scan_matching::{search, rtcsm, fast_csm, nonlinear}` | `mapping/internal/2d/scan_matching/*` | nonlinear = own LM on the Ceres residuals with a Catmull-Rom bicubic |
| `extrapolator` | `mapping/pose_extrapolator.cc` (2D reduction) | |
| `motion_filter` | `mapping/internal/motion_filter.cc` | |
| `local` | `mapping/internal/2d/local_trajectory_builder_2d.cc` | |
| `graph::{constraints, spa}` | `constraint_builder_2d.cc`, `optimization_problem_2d.cc`, `spa_cost_function_2d.cc` | own sparse LM; Huber on loop closures |
| `localization` | pure-localization mode of `pose_graph_2d.cc` + trimmer | plus phase-5 relocalizer |
| `io::{pbstream, carmen, map}` | `io/proto_stream.cc` format (gzip-framed protobufs) | own protobuf wire reader; CARMEN logs parsed by our own reader |
