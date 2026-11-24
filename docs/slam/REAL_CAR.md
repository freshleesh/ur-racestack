# unicorn-slam on the real car

Status: validated offline on the car's 38 recordings of 2026-11-11 with GLIM ground truth (sections "Measured on real
data" and "Real-car configuration" below), not yet run live on the car; the rest is the bring-up procedure and what to
record on the first live drive.

## What replaces what

| stack (Cartographer) | unicorn-slam |
|---|---|
| `mapping.launch.xml` → `cartographer_node` with `mapping_2d.lua` | `slam_node` with `mode:=mapping` |
| `cartographer_ros` `finish_trajectory` + `write_state` → `.pbstream`, then `pbstream_to_ros_map` | `/slam/write_map` (std_srvs/Trigger) → `<map_output>.pgm` + `.yaml` |
| `localization.launch.xml` → `cartographer_node -load_state_filename f.pbstream` with `localization_2d.lua` | `slam_node` with `map_path:=f.pbstream` (existing maps keep working) or `map_path:=<map>.yaml` |
| `/tracked_pose` → EKF (`ekf_cartographer.yaml`) | same topic and frame (`map`, PoseStamped, tracking frame `base_link`) |
| `set_initial_pose_node` → `/start_trajectory` | `/initialpose` directly (PoseWithCovarianceStamped in `map`) |
| `global_sampling_ratio = 0` (no recovery) | automatic relocalization with an ambiguity check and a two-step confirmation (`relocalization:=true`, RESULTS §8.4) |
| background optimization threads | the pose graph runs on a worker thread (`threaded_graph:=true`, RESULTS §8.5) |

Frames: `slam_node` reads `base_link → laser` from TF (as cartographer_ros reads the URDF).
`publish_to_tf` defaults to false: the EKF owns `map → base_link`, as in the stack.

## Sensors

- `/scan`: the lidar driver's `LaserScan`. **Keep `time_increment` filled in** (the UST-10LX
  driver does): every beam is unwarped with its own time. A scan with `time_increment = 0` is
  treated as instantaneous.
- Wheel odometry (`odom_topic`, default `/vesc/odom`): **use it** (`use_odometry:=true`, the
  default). This is the single largest measured difference against the stack's Cartographer
  configuration (`use_odometry = false`): on the sim race start the front end otherwise freezes
  on the straight (RESULTS §2, §8.1). Only the velocity enters the front end; odometry is never
  a graph constraint (stack: odometry weights 0), so slip does not bend the map.
- IMU (`imu_topic`, default empty): optional. With it, the yaw rate comes from the gyro. Without
  it, from odometry.

## Building a map

1. Drive slowly (≈ 0.5 of race speed; the sim map used for localization was built at v0.5 and
   reached ATE 0.02 m) for 2–3 laps, with both walls visible.
2. `ros2 launch ... slam_node mode:=mapping map_output:=/path/to/maps/<name>/<name>`.
3. Watch `/map` (republished every 10 s) and `/tracked_pose`.
4. `ros2 service call /slam/write_map std_srvs/srv/Trigger` → final optimization (200
   iterations) and `<name>.pgm/.yaml`.
5. Check: walls one cell thick, no doubled walls at the start/finish line (loop closure).

## Localizing

`ros2 run unicorn_slam_nodes slam_node --ros-args -p map_path:=<map>.pbstream|.yaml -p odom_topic:=/vesc/odom`
then give the initial pose in RViz (`/initialpose`) with the car **standing still**. Cartographer
also needs this: in the benchmark its first pose arrives ~2.5 s after start (RESULTS §4). If no
initial pose is given, `slam_node` initializes globally from the first scans. On a
self-similar track it then refuses ambiguous solutions and keeps trying every second.

## Measured on real data (2026-11-14, Learning_based_io, 38 runs)

Offline evaluation on the real car's recordings (2026-11-11) with a 2D map of the real room built from the same data
(`data/maps/kd_1111_v1_real/`). Results, runner and commands: `/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-14-real-localization-eval/` (`run.md`, `tables.md`);
runner `crates/unicorn-slam-bench/examples/real_loc.rs`, scripts `crates/unicorn-slam-bench/scripts/real1111/`.

| configuration | position error median / p95 | heading p95 | time lost (> 0.3 m) |
|---|---|---|---|
| localization, gyro + scans (no wheel odometry) | 0.037 / 0.10 m | 0.36 deg | 1.6 % |
| localization, documented default (wheel odometry + gyro) | 0.091 / 3.92 m | 16.6 deg | 36.8 % |
| unicorn-pf with the stack's `pf.yaml` | 0.116 / 2.38 m | 68.8 deg | 20.7 % |

* **Do not feed `/vesc/odom` as configured on this car.** Its distance scale depends on the tires (0.89-1.02), its yaw
  rate (from the steering command) is 1.64-2.68x the true one, and it is useless in wheelspin and slides. The
  "use odometry" default came from the simulator. Start with gyro + scans; wheel speed alone, with an online scale and
  a slip gate, is the thing to try next (done in phase 2, below).
* **Relocalization acceptance score 0.6 is too strict for a real map**: 93 % of correctly localized scans score below it
  (median 0.47); 846 of 920 attempts were rejected.
* **Mask the floor band**: the Hokuyo sees the floor (15-22 % of points, 3-5 m ahead-left); bearing -45..+90 deg,
  range < 5 m. **Scan header stamps are 28.18 ms late.** Laser in the IMU frame (rotated 180 deg about z):
  +4.62 cm, +4.58 cm, -1.936 deg.
* Not solved by any configuration: high-grip donuts (about 1 g, roll up to 3 deg; beyond 1 deg roll 15-21 % of beams
  land off the map). Gyro + scans also fails when a run starts already moving at 5.6 m/s.
* The ground truth (GLIM) uses the same IMU, so heading errors may look better than they are.

### Real-car configuration (2026-11-14, phase 2): `ros/config/slam_real_car.yaml`

Same 38 runs and metrics. Results and commands:
`/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-14-real-car-config/` (`run.md`, `summary.md`).
"Identified gains": the car's system identification (HMCLab_Isaac62 `sysid/`): 3059 / 3176 / 3500 ERPM per m/s for
the taped / normal / slick tires (`vesc.yaml`: 3447.54), steering angle = 1.462 (servo - 0.4394) rad, 65 ms actuator.

| configuration (all: gyro, floor band masked) | median / p95 | heading p95 | time lost | runs lost / ended lost |
|---|---|---|---|---|
| A: gyro + scans (phase 1) | 0.037 / 0.100 m | 0.36 deg | 1.65 % | 4 / 2 |
| B: `/vesc/odom` as the stack computes it with `vesc.yaml` fixed (identified gains + actuator) | 0.081 / 3.29 m | 12.8 deg | 36.5 % | 27 / 22 |
| C: wheel speed only (identified gain), heading from the gyro, slip gate | 0.037 / 0.098 m | 0.35 deg | 0.69 % | 2 / 2 |
| C + `carry_velocity` + `reloc_min_score` 0.45 (**proposed**) | 0.037 / 0.098 m | 0.36 deg | 0.54 % | 2 / 1 |

* **Fixing `vesc.yaml` does not make `/vesc/odom` usable.** The distance scale becomes right (wheel / GT distance
  0.998-1.019 on the 14 grip laps), but the wheel is still wrong in wheelspin, locking and slides (B: spin 87 %, donut
  94 %, launch 42 % lost), and the kinematic steering yaw rate stays 1.6-1.9x the true one on fast laps (tire slip).
  The yaw does not matter with the gyro (B with and without the steering delay: same results); the speed does.
* **Wheel speed with a slip gate is safe and fixes the launches.** The gate ignores the wheel while the
  wheel-implied acceleration exceeds the tires' friction limit (mu*g) or the wheel velocity differs from the
  scan-matched one by > 0.5 m/s, and for 0.5 s after. It equals gyro + scans wherever that works and fixes
  launch_slick_2 (moving start, lost 56.7 % -> 0 %) and launch_normal_2 (p95 0.43 -> 0.06 m). Without the gate (C0)
  it fails like B. It is also stable: moving every scan time by 0.1 ms moves no run between tracked and lost (p95
  within 4 cm outside the two high-grip donuts, total 0.68 vs 0.69 %), while gyro + scans then flips two runs
  (launch_normal_2 12 % -> 0 % lost, fast_normal_1 0 -> 2.5 %). The gate also keeps wheel slip out of the online
  scale estimate (without it 16 of 38 runs end more than 2 % off, 6 at its +-6.8 % bound; with it all stay within
  0.9 %).
* **Carry the velocity across tracking restarts.** Phase 1's launch_normal_2 error was not the long walls alone: a
  correct relocalization (0.10 m) at speed restarted tracking with zero velocity. `carry_velocity` alone (A-E:
  gyro + scans, velocity carried and seeded from the wheel speed at the start) also reaches 0.68 % lost. A lower
  acceptance score needs it: C at 0.45 without it loses 1.46 %, with it 0.54 %. Without it a very_fast lap fell into
  a cascade (lost 16 %): each correct correction at 2-7 m/s with the gate closed restarted tracking at standstill,
  the error grew to 0.4-1.5 m within 0.5 s, the next search corrected it again (17 corrections).
* **Robust to the calibration**: one friction limit for every tire set (the taped tires' 3.76 m/s^2) gives the same
  result, and so does the uncalibrated wheel speed (`vesc.yaml` gain, 0.68 % lost): the gate and the online scale
  absorb it. Gate speed 0.3-0.5 m/s and hold 0.25-1.0 s give the same; 1.0 m/s lets slip through (0.92 %).
* **Correct the scan stamps on the car**: without the 28.18 ms correction the median error doubles (0.077 m) and the
  heading p95 is 4.9 deg (C-E; gyro + scans the same): the pose then refers to an earlier time than its stamp.
* **Relocalization acceptance score 0.45** (derived from this map's scores): over the 1,185 distinct full-map
  searches of the sweep and the kidnap test, the best candidate was always the right place; the wrong places the
  searches scored (distinct alternatives > 0.5 m off, n = 1,160) reach p99 0.42 and max 0.50, the correct best
  candidates p10 0.44 and median 0.51. 0.45 lies above 99 % of the wrong places and accepts 86 % of the correct
  candidates (0.6: 7 %); 0.50 would exclude every wrong place seen (59 % accepted). No search applied a wrong pose at
  any threshold from 0.35 to 0.6. Kidnap test (initial pose 3.2 m / 46 deg off): at 0.45 all 38 runs recover
  (median 0.48 s, max 1.5 s); at 0.6 five never do and the rest take a median 12.5 s. Re-derive it on a new map the
  same way (`reloc_eval.py`: the wrong-place p99, rounded up).
* **Set per tire set on the car**: `odom_speed_scale` (true / `vesc.yaml` ERPM gain: 1.1269 / 1.0855 / 0.9849,
  or 1.0 once `vesc.yaml` carries the identified gain) and `slip_gate_max_accel` (6.5 / 9.0 / 7.0 m/s^2 since 2026-11-15:
  p99.9 of the gate's own measure in grip on one fast lap, capped at the VESC ramp for taped and slick;
  before, mu*g 3.76 / 13.19 / 5.78; results/2026-11-15-tire-accel-limit).
  Also `scan_time_offset: -0.02818`, the floor mask, and `base_link -> laser` = (0.3116, 0.0233) m, 0 deg in TF.
* **Relocalization guards** (2026-11-15/16): `reloc_hold_next_search_only` and `reloc_along_odom_guard` (PARAMS.md). The second needs a slam_node built
  from the 2026-11-16 sources (older builds ignore the key). On the car, `decision Refuse` in the log should only ever be a > 0.5 m along-track
  result while the car is tracking; a refusal while the car is really lost on a straight would be the guard's failure mode (wheel scale off by
  more than ~5 % before the map scale has data: check `odom_speed_scale` for the tire set).

### The real-car configuration in the Isaac simulator (2026-11-15)

`ros/config/slam_real_car_sim.yaml` is `slam_real_car.yaml` for HMCLab_Isaac62 `scripts/ros2_sim.py`: `scan_time_offset`
0 (simulated stamps are not late), `odom_speed_scale` 1.0 (the simulated wheel speed has no ERPM gain error),
`slip_gate_max_accel` 19.6 m/s^2 (mu*g of the simulated contact: PhysX combines the tire material, static 2.0 / dynamic
1.8 with combine mode multiply, with the ground's 1.0 / 0.9 to static 2.0; the stack drives the simulated car at up to
9-11 m/s^2 without sliding), and `floor_mask` left to the launch argument `slam_floor_mask` (true only with
`--scan-like-real`, which adds the Hokuyo's floor returns). `race_sim_slam.launch.xml` loads it with
`slam_params:=/work/unicorn-rs/ros/config/slam_real_car_sim.yaml`, after its own arguments, so the file wins.

With `slam_node` rebuilt on 2026-11-15 (`ros/slam_install.sh`; until then the new parameters were only compile-checked)
the node starts with the file (its command line ends with `--params-file .../slam_real_car_sim.yaml`; it subscribes to
`/imu/data`, which only the file asks for), logs no error or warning and finishes cleanly. Map `f`, 90 s, live
(`SLAM=1 HMCLab_Isaac62/scripts/ros2/run_with_unicorn_stack.sh f 90`), position error over the whole run as
`slam_live_monitor.py` computes it; results in `/mnt/ext/ryu2/research/racing-isaac-sim/results/2026-11-15-scan-fix-rerun/`:

| simulated scan | `slam_node` configuration | runs | position p95 / max [m] | heading p95 [deg] | wall contacts |
|---|---|---|---|---|---|
| laser origin (fixed 2026-11-15) | default | 1 (+3 with the 2026-11-11 build) | 1.04 / 2.04 (1.03-1.19 / 1.30-2.24) | 0.72 (0.61-0.72) | 0 (1, 0, 0) |
| laser origin | real car, sim copy | 2 | 0.56, 0.11 / 1.19, 2.97 | 0.52, 0.34 | 3, 20 |
| `--scan-like-real` | default + `slam_floor_mask:=true` | 2 | 0.11, 1.66 / 1.06, 1.73 | 2.0, 41.5 | 0, 1 |
| `--scan-like-real` | real car, sim copy + floor mask | 2 | 0.32, 0.49 / 1.49, 2.13 | 4.5, 1.4 | 2, 8 |

* Both configurations jumped 0.6-3 m along the track on map `f`'s top straight and at the left straight's entry. Not a
  pixel-staircase artefact: smooth walls and perfect odometry jump as well
  (`/mnt/ext/ryu2/research/racing-isaac-sim/results/2026-11-15-smooth-walls/`). Cause (RESULTS §8.14): Cartographer's 15 m
  constraint-distance gate measured each scan's distance from the frozen map's submap origin, and a map loaded from a ROS
  `.yaml` is one submap at the map origin (0, 0), so the 41 % of map `f`'s lap farther than 15 m from it never got a
  frozen-map constraint. About 4 s into that stretch the trimmer left 1-3 old (biased) constraints, and the next
  optimization moved the trajectory 0.6-1.1 m; at re-entry the first new constraints, along-track look-alikes on the left
  straight, outvoted the few old ones. **Fixed by `ros_map_distance_gate`** (slam_node parameter, default false: no
  distance gate on a ROS-map frozen map; true = the old behaviour, bit for bit). Default configuration in the simulator,
  4 + 4 runs: tracking jumps 8 -> 0, position p95 1.1-2.3 -> 0.06-0.15 m; the same recorded inputs replayed: graph jumps
  20 -> 0 (default) and 11 -> 0 (real-car copy). Real data, 38 runs with `slam_real_car.yaml`: p95 0.098 -> 0.093 m, median
  0.037 -> 0.035 m, time lost 0.54 -> 0.59 % (one high-grip donut run, lost with either setting). The real room map also
  extends beyond 15 m of its origin (27 of the 38 runs drive there), so the fix matters on the car; keep the default.
  Still open in the simulator, separate from this: with the real-car copy the front end drifts on the straights while the
  slip gate is closed (16-76 % of the driving time in the replays). Results:
  `/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-15-slam-jumps/`.
* In corners the real-car configuration's pose is as good as the default's (cross-track -1.5 to -2 cm). What differs is
  the published twist: the gyro yaw rate (default: the steering-derived `/vesc/odom` yaw rate, 1.08-1.10x the true one in
  this simulator) and the speed in odometry units. With it unicorn-next touched the walls in the three tightest corners
  at 2-3.6 m/s (3 and 20 contact onsets against 0). The cause is not a localization option but unicorn-next's online
  actuation-delay identification: with the true (gyro) yaw rate in its odometry it settles at its largest candidate,
  80 ms, 46-95 % of the time (the true yaw rate lags the commanded-steering yaw rate by ~64 ms in this simulator) and takes
  the three tightest corners ~5 cm closer to the wall. Corner passes within 5 cm of the wall: 66 of 214 with the
  identification on, 0 of 60 with `zoo_driver:=next+delay_id=false`; laps 15.3-15.7 s vs 13.7-14.7 s. One option at a
  time, 42 runs: `/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-15-real-car-config-in-sim/`; next's
  `docs/next/REAL_CAR.md` §2.6.
* The floor mask (-45..+90 deg, < 5 m) also drops the walls of a narrow track that lie in that band; in the S-section of
  map `f` the heading went off by 35-44 deg three times. Without the mask, `--scan-like-real` scans lost the default
  configuration for good (3 m, the car stopped; relocalization best scores 0.43-0.59 < 0.6).

## What to record on the first drive (to close the open questions)

- A rosbag of `/scan`, `/vesc/odom`, `/imu`, `/tf_static` for a mapping run and for 3+
  localization runs at race pace, recorded as **uncompressed MCAP** (Jazzy's default storage;
  `--storage-preset-profile none` or convert compressed bags with `ros2 bag convert`). Import:
  `slam-bench import-bag --mcap <bag>/<file>.mcap --scan /scan --imu /vesc/sensors/imu
  --odom /vesc/odom --out car.usds`; base→laser comes from `/tf_static`. Then every bench mode
  (`run --mode mapping|localization|pf`, `eval-relations`, the Cartographer harness) runs on it.
  Stop the recorder with SIGINT/SIGTERM so the bag gets its footer; a bag cut off without one
  is still read up to the cut (`truncated: true` in the import stats). In sim, `BAG=1
  ros/slam_live.sh` records the same topics plus the truth, and `--truth /car_state/odom`
  imports it (RESULTS §8.8).
  Recording `/scan` with the bag recorder made scans reach `slam_node` up to ~140 ms late in
  bunches (sim: p99 lag 80–113 ms with the recorder, ≈ 1 ms without; RESULTS §8.11). Watch
  `/slam/scan_lag_ms` on the car; if it rises while recording, record fewer topics or with a
  best-effort QoS override for `/scan`.
- Ground truth: none on the car. Use (a) loop-closure consistency (the same corner on every lap)
  and (b) Cartographer's own offline result as a reference, as PLAN.md §2 says.
- `/slam/latency_ms` (per scan) and the node's CPU (`top -p`); sim reference 3.2 ms mean, 7–8 ms p99.

## Output conventions

- `/slam/odom` (or `odom_out_topic`): pose in `map`, twist in the body frame with
  `linear.y = 0` (speed along the heading in `linear.x`, yaw rate from gyro/odometry), like the
  VESC odometry and the simulator. The estimate's own lateral velocity is not published: it is
  not a measured sideslip and unicorn-next's safety filter reads `vy` as one (RESULTS §5.1).

- `/tracked_pose/cov` (PoseWithCovarianceStamped, `map`) and the Odometry output's
  `pose.covariance` (x, y, yaw entries [0, 1, 6, 7, 35]; z/roll/pitch 0) carry the localization
  covariance (RESULTS §8.7: consistent in sim, NEES 2.3 ± 0.4 live; under-covers the lateral
  error at corner entry after a long straight). The real stack's EKF (`ekf_cartographer.yaml`) could take
  `/tracked_pose/cov` as a `pose0` input instead of the fixed covariance that `pose_to_odom_node`
  adds to `/tracked_pose`; not done, and not validated on the car.

## Published speed (`publish_scaled_speed`): OFF on the car

`slam_node` estimates the wheel-odometry scale from the frozen map (RESULTS §8.10) and always uses
it for the pose (the extrapolators run on scaled odometry). Whether the *published* speed
(`/slam/odom` twist.linear.x) is scaled is a separate switch:

- **Sim: on** (default). The simulator regulates the TRUE speed; unicorn-next commands
  `u = v_meas + a_des / kp`, so a published speed in odometry units (+2.7 % on seed 2) makes the
  car drive ≈ 7 % faster and enter the first corner at 1.8–1.9 × the plan (RESULTS §8.10).
  Publishing the true speed removes that mismatch.
- **Car: set `publish_scaled_speed:=false`.** The VESC regulates its own ERPM-based speed, which
  carries the same scale error as the odometry it reports. With `u = v_meas + a/kp`, a published
  true speed would create the mismatch the other way round (command in VESC units, feedback in
  true units). Keep it off until racing-next's plan-based speed command lands.
- Either way, `/slam/odom_scale` (Float32, true / odometry distance, 1.0 until the first
  map-observed window) and a log line every 10 s report the estimate: on the car it is a check
  of the ERPM gain calibration (next's REAL_CAR §2.5). A value off 1 by more than σ_scale means
  the gain is off.

## Covariance calibration on the car

Both parameters are measured, not tuned (PARAMS.md):
- `odom_scale_sigma`: drive ≥ 3 laps of a known lap length L (raceline length from
  `global_waypoints.json`, laps counted by the timing line). Per lap: ratio r = odometry distance
  / L. Set `odom_scale_sigma` = the standard deviation of r, plus |mean r − 1| if the scale is not
  corrected in the VESC config. Sim value 0.017 (the simulator's ±3 % uniform scale error).
- `position_floor_sigma`: from a recorded bag with a reference (Cartographer offline or the
  loop-closure-consistent map), pick the smallest value in {0.03, 0.035, 0.04, 0.05, 0.07} m whose
  mean NEES on half of the runs is ≤ 2, then check it on the other half (`scripts/nees.py`).
  Sim value 0.035 m.

## Known limitations (measured in sim)

- Smooth, featureless walls make the scan matcher degenerate (arcs: rotation; straights:
  translation). The rotation prior at the prediction (default) and wheel odometry are what keep
  it on track (RESULTS §8). A real track with air-duct barriers is that case.
- One full-map relocalization search costs 0.26–0.67 s on one core and a real recovery needs two
  (0.47 s from a 2 m kidnap in sim). Both run off the scan thread but compete for CPU with the
  rest of the stack while lost. On the sim map, false "lost" alarms happen at one place per lap;
  they are confirmed and ignored, but each costs a search.
- Live in sim with realistic odometry the error p95 is 0.2–0.4 m (mean 6–7 cm); the along-track
  position on long straights comes from odometry (RESULTS §5, §8.3). Calibrate the wheel
  odometry scale on the car before trusting it at speed.
