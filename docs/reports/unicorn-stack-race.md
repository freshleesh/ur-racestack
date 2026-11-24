# unicorn-stack: full-stack race scenario

`crates/unicorn-stack/src/race.rs` (with `race/metrics.rs`, `race/scenario.rs`, `race/vel.rs`) and the
`race` binary run the graph of `stack_master/launch/race.launch.xml` + `base_system.launch.xml` with
`sim:=true` in one thread, without ROS, from one seed. It is the before/after measure for fixes to known
bugs. No other crate was changed, and no bug was fixed.

**The main caveat:** the original stack was not run in closed loop for comparison. Each ported node has
parity tests against its original, but behaviour that only appears in closed loop, such as the crash in
section 4, cannot be attributed to the original by measurement. I say where I am inferring.

## 1. Data flow against the launch files

**Scheduler.** A fixed 2.5 ms tick, the GCD of all node periods. Each node is a timer on that grid, first
firing one period after t = 0. Nodes due in the same tick run in one fixed order, upstream first.

**Message delay: zero.** A publisher calls its subscribers directly, so a message is visible to every node
that runs later in the same tick, and to earlier ones on their next firing. Computation takes no simulated
time.

| Node (launch name) | Rust | Rate | Rate source |
|---|---|---:|---|
| `bridge` | `unicorn_virtual::GymBridge`, `num_agent 1`, `use_external_opponent true` | physics 80 Hz, scan 40 Hz, 2160 beams | `sim.yaml`, `gym_bridge_launch.py`, bridge defaults |
| `opponent_vehicle` | `OpponentVehicle` (kinematic, not in the physics sim) | 40 Hz | virtual report |
| `opponent_controller` | `OpponentController`, mode `path` | 40 Hz | virtual report |
| `static_obstacle_manager` | `StaticObstacleManager`, size 0.3 | 10 Hz | virtual report |
| `scan_overlay` | `ScanOverlay`, `/scan_raw` to `/scan` | per scan | launch |
| `tracking_merger` | `TrackingMerger`, mode `overlay` | 25 Hz | virtual report |
| `global_republisher` | waypoints from `GlobalWaypoints` | 0.5 Hz, first at t = 2 s | `global_trajectory_publisher.py` |
| `speed_sector_tuner` | `SectorTuner` | 2 Hz | tools report |
| `ot_sector_tuner` | `OvertakingInterpolator` | 2 Hz | tools report |
| `frenet_odom_republisher` | `FrenetOdomRepublisher` | per odom | launch |
| `detect`, `tracking` | `Detect`, `StaticDynamic` | 40 Hz each | `opponent_tracker_params.yaml` |
| `state_machine` | `StateMachine` + `VelAdapter` over `unicorn_globalplan::vel_planner` | 80 Hz | `state_machine_params.yaml` |
| `recovery_spliner_node` | `RecoverySpliner` | 40 Hz | planner report |
| `start_planner` | `StartSplineV2` | 20 Hz | planner report |
| `static_avoidance_planner` | `StaticAvoidance` | 20 Hz | planner report |
| `planner_change` or `planner_sqp` | `LaneChange` (default) or `SqpAvoidance` | 20 Hz | overtake report |
| `waypoint_updater` | `UpdateWaypoints` | 1 Hz | planner report |
| `OpponentHalflap` | `OpponentTrajectoryNode` | 25 Hz, 50 Hz in its wait loop | prediction report |
| `GP_trajectory` | `GpOppTrajNode` | per message | prediction report |
| `opponent_propagation_predictor` | `OppTrajPredictor` | 10 Hz | prediction report |
| `controller_manager` | `L1Controller`, `Ftg` (logic of `ros/src/bin/controller_manager.rs`) | 50 Hz | `controller_manager` |
| `simple_mux` | `SimpleMux`, `sim true` | 50 Hz | launch |

**Velocity planner:** no adapter existed in `unicorn-state-machine` when I checked, so `race/vel.rs` implements
`VelocityPlanner` over `calc_vel_profile`, as `state_machine_node.py:1126` calls it. It loads
`config/SIM`, because the launch sets `racecar_version` to SIM.

**Opponent choice:** I used the launch file's `OpponentVehicle`, `OpponentController` and `ScanOverlay`
rather than a second car in the physics sim, because `gym_bridge_launch.py` hard-codes
`use_external_opponent: True`. It reaches the ego through the overlay on `/scan` and the real detect and
track pipeline; `opponent_near_coverage` in section 3 measures this. Its speed is the path speed times the
scale.

## 2. Deviations from the real ROS graph

**Timing**
- Zero delay and zero computation time. A real run has latency, jitter, and a GP fit that takes real time
  (measured here: about 190-250 ms mean, up to about 450 ms). Here the fit finishes in the same tick, so no
  `/proj_opponent_trajectory` message is dropped during it, which the original's `wait_for_message` would do.
- All timers have phase 0 and a fixed order. The real phases are arbitrary and change between runs. The
  sector tuner's compounding length in particular depends on this phase (see 4.5).
- `simple_mux` runs right after the controller in the same tick, so that hop adds no delay. In ROS it adds 0-20 ms.

**Nodes not run**
- `lap_analyser`: the summary computes laps itself.
- `frenet_conversion_server`: the Rust `OppTrajPredictor` has no service clients.
- `robot_state_publisher`: TF is computed directly, with the URDF's 0.275 m laser offset and no lookup delay.
  The bridge casts from 0.27 m, a 5 mm mismatch that is in the original.
- `keyboard_joy`, RViz, all marker output, the opponent's own lidar (not needed in `path` mode).

**Stated in `param_overrides` of every summary**
- `bridge.sx, sy, stheta`: the scenario pose, instead of `sim.yaml`'s (0.5, 1.25, -0.7).
- `simple_mux`: autodrive selected at t = 0 by a synthetic joystick message (button 5).
- `opponent_controller.max_speed`: inf, instead of 2.0, because the cap would override the speed scale.
- `opponent_controller` path speeds: raceline times the scale. Mode `path` is set when the ego first moves.
- `ot_sector_tuner.Overtaking_sector<i>`, `Sector<i>.scaling`, `Sector<i>.only_FTG`: in-memory yaml edits. A test
  confirms the file is unchanged.
- START procedure: pose click at t = 3.0, `save_start_traj` at t = 3.3 (`late_start` only).

**Other**
- `update_waypoints` uses simulated time, where the original uses `time.time()`.
- `sim.yaml`'s `drive_timeout_sec` is read by neither the Python bridge nor the Rust one, so nothing is lost.
- Only scan ranges and drive commands are narrowed to `f32`, and merger data as the crates define it. Other
  fields stay `f64`.
- A run stops 1 s after a wall hit, because a gym agent stays frozen after one. `terminated` says so.
- No IMU, as in the original sim (`gym_bridge_launch.py`: "TODO: add IMU"). `yaw_rate` and `acc_now` stay zero.
- Localization is ground truth, as in the sim launch: no PF or Cartographer in the loop.

## 3. Scenarios and results

| Preset | Setup | Duration |
|---|---|---:|
| `timetrial` | No opponent, start at s = 0 | 60 s |
| `timetrial_scaled` | As above, `Sector*.scaling` 0.9, to expose compounding | 60 s |
| `ftg_zone` | As above, `only_FTG` on sector 1, the only way to reach FTGONLY | 60 s |
| `static_obstacle` | Static 0.3 m obstacle on the raceline at s = 30 ± 0.1, d = 0 ± 0.1 | 60 s |
| `recovery` | Start at s = 10, d = 0.5 ± 0.05, heading error 0.35 ± 0.05 rad | 40 s |
| `late_start` | Same pose, with START spline v2 to a click 4 m ahead | 40 s |
| `slow_opponent` | Opponent at s = 12 ± 0.5, 60% raceline speed, **shipped** `ot_flag: false` | 180 s |
| `slow_opponent_ot` | Same with both `ot_flag` true. `_50` and `_70` set the speed scale, `_sqp` the planner | 180 s |
| `slow_opponent_ot_boxnoise` | Same, 0.01 m noise on overlaid beams; `_nojitter` also removes placement jitter | 180 s |
| `finish_line` | Ego at s = 58, opponent at s = 70 ± 0.5, 60%, both `ot_flag` true; `_sqp` uses SQP | 180 s |

**What a seed changes.** This matters for reading the tables:
- `noise` is on (0.01 m per beam, seeded), but it does not reach the driven path in most scenarios. Walls
  produce no detections, and `scan_overlay` writes exact ranges on beams hitting a virtual object, so
  perception sees those objects without noise. That is the original's overlay logic.
- `timetrial` and `timetrial_scaled` give the **same trajectory hash for all 10 seeds**. A `std` of zero there
  means deterministic, not robust.
- Without placement jitter, `slow_opponent_ot` also gave one hash across 4 seeds (60 s runs). So the spread in
  the opponent tables comes from `placement_jitter_m`, and for `static_obstacle` from `static_jitter_m`.
- `--box-noise` is a stated deviation that makes the seed reach perception directly.

n = 10 (seeds 1..10). Format: mean ± std [min, max], or one value if all seeds agree. A dash means the metric
does not apply.

**Laps and contact**

| scenario | laps | best lap s | mean lap s | wall | opp contact | static contact | min gap opp m | min gap static m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `timetrial` | 3.0 | 18.28 | 18.35 | 0.0 | 0.0 | 0.0 | - | - |
| `timetrial_scaled` | 2.0 | 20.22 | 20.47 | 0.0 | 0.0 | 0.0 | - | - |
| `ftg_zone` | 1.0 | 37.34 ± 0.04 [37.27, 37.42] | 37.34 ± 0.04 [37.27, 37.42] | 0.0 | 0.0 | 0.0 | - | - |
| `static_obstacle` | 3.0 | 18.34 ± 0.02 [18.32, 18.36] | 18.43 ± 0.03 [18.40, 18.52] | 0.0 | 0.0 | 0.0 | - | 0.22 ± 0.00 [0.21, 0.22] |
| `recovery` | 2.0 | 18.27 ± 0.00 [18.26, 18.28] | 18.65 ± 0.01 [18.65, 18.66] | 0.0 | 0.0 | 0.0 | - | - |
| `late_start` | 2.0 | 18.27 ± 0.01 [18.26, 18.27] | 18.61 ± 0.00 [18.61, 18.62] | 0.0 | 0.0 | 0.0 | - | - |
| `slow_opponent` | 6.0 | 26.48 ± 0.12 [26.26, 26.69] | 29.26 ± 0.02 [29.22, 29.29] | 0.0 | 0.0 | 0.0 | 2.29 ± 0.00 [2.28, 2.29] | - |
| `slow_opponent_ot_50` | 8.0 | 18.27 ± 0.01 [18.26, 18.27] | 21.85 ± 0.03 [21.81, 21.89] | 0.0 | 0.0 | 0.0 | 0.26 ± 0.13 [0.19, 0.53] | - |
| `slow_opponent_ot` | 7.9 ± 0.3 [7.0, 8.0] | 18.27 ± 0.01 [18.26, 18.28] | 21.98 ± 1.00 [21.45, 24.81] | 0.0 | 0.0 | 0.0 | 0.26 ± 0.08 [0.20, 0.43] | - |
| `slow_opponent_ot_70` | 3.7 ± 2.5 [1.0, 7.0] | 22.83 ± 0.11 [22.64, 23.02] | 24.55 ± 0.99 [22.74, 25.30] | 0.7 ± 0.5 [0.0, 1.0] | 0.0 | 0.0 | 1.58 ± 0.22 [1.17, 1.94] | - |
| `slow_opponent_ot_sqp` | 8.0 | 18.27 ± 0.01 [18.26, 18.28] | 21.11 ± 0.57 [20.58, 21.96] | 0.0 | 0.0 | 0.0 | 0.20 ± 0.07 [0.09, 0.30] | - |
| `slow_opponent_ot_boxnoise` | 7.9 ± 0.3 [7.0, 8.0] | 18.27 ± 0.01 [18.26, 18.28] | 21.76 ± 0.52 [21.44, 23.14] | 0.0 | 0.0 | 0.0 | 0.22 ± 0.05 [0.20, 0.38] | - |
| `slow_opponent_ot_boxnoise_nojitter` | 8.0 | 18.27 ± 0.01 [18.26, 18.28] | 21.69 ± 0.11 [21.44, 21.92] | 0.0 | 0.0 | 0.0 | 0.31 ± 0.10 [0.20, 0.43] | - |
| `finish_line` | 7.4 ± 0.5 [7.0, 8.0] | 18.26 ± 0.00 [18.26, 18.28] | 22.76 ± 0.88 [21.88, 23.79] | 0.0 | 0.0 | 0.0 | 0.31 ± 0.11 [0.19, 0.49] | - |
| `finish_line_sqp` | 8.0 | 18.26 ± 0.00 [18.26, 18.27] | 21.32 ± 0.29 [20.80, 21.65] | 0.0 | 0.0 | 0.0 | 0.21 ± 0.03 [0.19, 0.27] | - |

**Overtakes and states**

| scenario | completed | clean | in OVERTAKE | near line | OVERTAKE s | TRAILING s | GB_TRACK s | transitions |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `timetrial` | 0.0 | 0.0 | 0.0 | 0.0 | - | - | 57.5 | 0.0 |
| `timetrial_scaled` | 0.0 | 0.0 | 0.0 | 0.0 | - | - | 57.5 | 0.0 |
| `ftg_zone` | 0.0 | 0.0 | 0.0 | 0.0 | - | - | 18.7 ± 0.0 [18.7, 18.7] | 4.0 |
| `static_obstacle` | 0.0 | 0.0 | 0.0 | 0.0 | 12.8 ± 1.4 [10.7, 13.7] | 0.1 ± 0.0 [0.1, 0.1] | 44.4 ± 1.1 [43.7, 46.0] | 9.6 ± 1.0 [9.0, 11.0] |
| `recovery` | 0.0 | 0.0 | 0.0 | 0.0 | - | - | 35.8 ± 0.0 [35.7, 35.8] | 1.0 |
| `late_start` | 0.0 | 0.0 | 0.0 | 0.0 | - | - | 34.4 ± 0.0 [34.4, 34.4] | 2.0 |
| `slow_opponent` | 0.0 | 0.0 | 0.0 | 0.0 | 0.3 ± 0.2 [0.2, 0.6] | 172.6 ± 0.3 [172.0, 173.0] | 4.6 ± 0.2 [4.3, 4.9] | 7.0 |
| `slow_opponent_ot_50` | 3.0 | 3.0 | 3.0 | 0.0 | 23.0 ± 0.9 [21.9, 25.0] | 49.9 ± 0.7 [49.3, 51.5] | 101.7 ± 1.1 [98.5, 102.3] | 38.9 ± 6.1 [30.0, 47.0] |
| `slow_opponent_ot` | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 2.3 ± 0.7 [1.0, 3.0] | 34.0 ± 7.7 [29.4, 55.6] | 50.8 ± 6.8 [45.3, 69.1] | 88.9 ± 14.1 [49.5, 98.5] | 61.7 ± 12.8 [50.0, 94.0] |
| `slow_opponent_ot_70` | 0.0 | 0.0 | 0.0 | 0.0 | 35.1 ± 24.0 [6.6, 68.9] | 58.5 ± 22.9 [30.5, 94.2] | 12.3 ± 4.6 [6.6, 19.1] | 112.8 ± 73.9 [28.0, 220.0] |
| `slow_opponent_ot_sqp` | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 0.7 ± 1.3 [0.0, 3.0] | 29.3 ± 6.7 [23.9, 41.2] | 44.8 ± 7.6 [38.1, 61.4] | 102.2 ± 12.9 [84.9, 113.9] | 53.1 ± 19.2 [33.0, 92.0] |
| `slow_opponent_ot_boxnoise` | 2.8 ± 0.4 [2.0, 3.0] | 2.8 ± 0.4 [2.0, 3.0] | 2.8 ± 0.4 [2.0, 3.0] | 1.8 ± 0.4 [1.0, 2.0] | 31.0 ± 2.0 [28.7, 35.5] | 49.1 ± 4.3 [45.5, 58.8] | 93.6 ± 6.0 [79.8, 98.6] | 59.3 ± 9.1 [48.0, 75.0] |
| `slow_opponent_ot_boxnoise_nojitter` | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 2.9 ± 0.3 [2.0, 3.0] | 2.4 ± 0.7 [1.0, 3.0] | 32.0 ± 1.2 [28.8, 33.5] | 49.1 ± 1.5 [46.6, 52.7] | 92.5 ± 2.2 [89.0, 98.0] | 59.9 ± 6.0 [48.0, 66.0] |
| `finish_line` | 2.1 ± 0.3 [2.0, 3.0] | 2.1 ± 0.3 [2.0, 3.0] | 2.1 ± 0.3 [2.0, 3.0] | 1.9 ± 0.3 [1.0, 2.0] | 37.0 ± 4.4 [32.8, 43.5] | 58.6 ± 4.8 [51.9, 65.4] | 78.4 ± 8.6 [68.2, 86.1] | 70.8 ± 11.6 [55.0, 92.0] |
| `finish_line_sqp` | 3.0 | 3.0 | 3.0 | 0.1 ± 0.3 [0.0, 1.0] | 28.3 ± 1.4 [26.7, 30.4] | 50.5 ± 4.3 [43.1, 55.9] | 98.1 ± 4.9 [92.3, 103.8] | 40.5 ± 12.7 [29.0, 72.0] |

**Recovery and lateral error**

| scenario | episodes | first exit s | max episode s | total s | mean abs d m | max abs d m | GB_TRACK mean abs d m |
|---|---:|---:|---:|---:|---:|---:|---:|
| `timetrial` | 0.0 | - | 0.00 | 0.00 | 0.037 | 0.10 | 0.037 |
| `timetrial_scaled` | 0.0 | - | 0.00 | 0.00 | 0.038 | 0.09 | 0.038 |
| `ftg_zone` | 1.0 | 1.59 ± 0.02 [1.56, 1.62] | 1.59 ± 0.02 [1.56, 1.62] | 1.59 ± 0.02 [1.56, 1.62] | 0.538 ± 0.010 [0.534, 0.566] | 2.55 ± 0.01 [2.53, 2.57] | 0.039 ± 0.000 [0.039, 0.040] |
| `static_obstacle` | 0.3 ± 0.5 [0.0, 1.0] | 0.67 ± 0.02 [0.65, 0.69] | 0.20 ± 0.32 [0.00, 0.69] | 0.20 ± 0.32 [0.00, 0.69] | 0.095 ± 0.003 [0.089, 0.101] | 0.77 ± 0.04 [0.69, 0.83] | 0.038 ± 0.001 [0.037, 0.039] |
| `recovery` | 1.0 | 1.72 ± 0.03 [1.66, 1.76] | 1.72 ± 0.03 [1.66, 1.76] | 1.72 ± 0.03 [1.66, 1.76] | 0.053 ± 0.001 [0.052, 0.055] | 0.55 ± 0.03 [0.50, 0.59] | 0.039 ± 0.001 [0.037, 0.039] |
| `late_start` | 1.0 | 0.82 | 0.82 | 0.82 | 0.055 ± 0.001 [0.054, 0.057] | 0.55 ± 0.03 [0.50, 0.59] | 0.038 ± 0.001 [0.037, 0.039] |
| `slow_opponent` | 0.0 | - | 0.00 | 0.00 | 0.031 ± 0.001 [0.030, 0.032] | 0.35 ± 0.08 [0.25, 0.49] | 0.034 ± 0.001 [0.033, 0.036] |
| `slow_opponent_ot_50` | 3.1 ± 0.3 [3.0, 4.0] | 0.41 ± 0.09 [0.21, 0.51] | 1.95 ± 0.10 [1.79, 2.06] | 2.89 ± 0.29 [2.41, 3.20] | 0.137 ± 0.007 [0.121, 0.143] | 1.53 ± 0.15 [1.25, 1.62] | 0.038 ± 0.000 [0.038, 0.039] |
| `slow_opponent_ot` | 4.5 ± 0.7 [3.0, 5.0] | 0.83 ± 0.57 [0.10, 1.51] | 1.48 ± 0.07 [1.38, 1.65] | 3.87 ± 0.95 [2.74, 5.31] | 0.194 ± 0.036 [0.170, 0.293] | 1.27 ± 0.07 [1.21, 1.43] | 0.038 ± 0.001 [0.037, 0.039] |
| `slow_opponent_ot_70` | 6.8 ± 4.2 [2.0, 16.0] | 0.22 ± 0.05 [0.15, 0.31] | 0.74 ± 0.43 [0.21, 1.49] | 3.00 ± 2.55 [0.40, 8.59] | 0.202 ± 0.046 [0.121, 0.249] | 1.32 ± 0.15 [1.20, 1.64] | 0.040 ± 0.005 [0.035, 0.048] |
| `slow_opponent_ot_sqp` | 2.8 ± 1.2 [1.0, 5.0] | 0.36 ± 0.29 [0.02, 0.84] | 0.57 ± 0.20 [0.36, 0.86] | 1.27 ± 0.92 [0.40, 2.90] | 0.138 ± 0.029 [0.114, 0.192] | 1.25 ± 0.17 [1.13, 1.60] | 0.038 ± 0.001 [0.037, 0.039] |
| `slow_opponent_ot_boxnoise` | 4.3 ± 0.7 [3.0, 5.0] | 1.16 ± 0.48 [0.24, 1.48] | 1.43 ± 0.16 [1.01, 1.60] | 3.80 ± 0.62 [2.58, 4.45] | 0.181 ± 0.011 [0.169, 0.204] | 1.32 ± 0.06 [1.23, 1.43] | 0.038 ± 0.000 [0.038, 0.039] |
| `slow_opponent_ot_boxnoise_nojitter` | 4.6 ± 0.5 [4.0, 5.0] | 0.84 ± 0.50 [0.24, 1.40] | 1.41 ± 0.10 [1.24, 1.54] | 3.85 ± 0.98 [2.26, 5.00] | 0.184 ± 0.008 [0.169, 0.192] | 1.29 ± 0.08 [1.21, 1.43] | 0.038 ± 0.000 [0.037, 0.039] |
| `finish_line` | 3.6 ± 0.7 [3.0, 5.0] | 1.40 ± 0.06 [1.31, 1.52] | 1.49 ± 0.12 [1.34, 1.69] | 3.47 ± 0.58 [2.81, 4.82] | 0.203 ± 0.024 [0.178, 0.237] | 1.26 ± 0.04 [1.25, 1.37] | 0.039 ± 0.001 [0.038, 0.039] |
| `finish_line_sqp` | 1.5 ± 1.1 [0.0, 4.0] | 0.31 ± 0.19 [0.01, 0.50] | 0.46 ± 0.30 [0.00, 1.04] | 0.62 ± 0.53 [0.00, 1.66] | 0.135 ± 0.005 [0.128, 0.143] | 1.24 ± 0.05 [1.19, 1.31] | 0.038 ± 0.001 [0.037, 0.039] |

**Tracking and planners**

| scenario | opp id switches | continuous | near coverage | opp static ticks | static id switches | false msgs | non-finite | planner errors | LC paths | SQP paths | SQP failed |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `timetrial` | 0.0 | 0.0 | - | 0.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `timetrial_scaled` | 0.0 | 0.0 | - | 0.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `ftg_zone` | 0.0 | 0.0 | - | 0.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `static_obstacle` | 0.0 | 0.0 | - | 0.0 | 2.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `recovery` | 0.0 | 0.0 | - | 0.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `late_start` | 0.0 | 0.0 | - | 0.0 | 0.0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `slow_opponent` | 2.0 | 0.1 ± 0.3 [0.0, 1.0] | 0.990 ± 0.001 [0.989, 0.992] | 15.4 ± 1.3 [14.0, 17.0] | 0.0 | 0 | 0 | 0 | 2740 ± 6 [2733, 2749] | 0 | 0 |
| `slow_opponent_ot_50` | 8.1 ± 0.3 [8.0, 9.0] | 0.0 | 0.958 ± 0.001 [0.956, 0.959] | 30.8 ± 2.0 [28.0, 35.0] | 0.0 | 0 | 0 | 0 | 387 ± 22 [352, 438] | 0 | 0 |
| `slow_opponent_ot` | 7.6 ± 1.8 [5.0, 11.0] | 0.1 ± 0.3 [0.0, 1.0] | 0.941 ± 0.011 [0.930, 0.970] | 35.6 ± 9.1 [23.0, 51.0] | 0.0 | 0 | 0 | 0 | 800 ± 202 [666, 1364] | 0 | 0 |
| `slow_opponent_ot_70` | 13.6 ± 8.5 [4.0, 29.0] | 2.3 ± 2.2 [0.0, 8.0] | 0.922 ± 0.016 [0.897, 0.941] | 33.0 ± 16.7 [13.0, 61.0] | 0.0 | 0 | 0 | 0 | 909 ± 610 [184, 1808] | 0 | 0 |
| `slow_opponent_ot_sqp` | 8.0 ± 1.6 [6.0, 11.0] | 0.6 ± 1.0 [0.0, 3.0] | 0.933 ± 0.025 [0.910, 0.977] | 27.2 ± 3.9 [23.0, 35.0] | 0.0 | 0 | 0 | 0 | 0 | 300 ± 103 [199, 440] | 807 ± 132 [670, 986] |
| `slow_opponent_ot_boxnoise` | 8.0 ± 1.3 [6.0, 10.0] | 0.0 | 0.939 ± 0.010 [0.931, 0.963] | 38.4 ± 9.4 [22.0, 51.0] | 0.0 | 0 | 0 | 0 | 724 ± 98 [648, 975] | 0 | 0 |
| `slow_opponent_ot_boxnoise_nojitter` | 7.8 ± 1.7 [6.0, 11.0] | 0.0 | 0.937 ± 0.004 [0.931, 0.942] | 36.8 ± 9.9 [29.0, 52.0] | 0.0 | 0 | 0 | 0 | 753 ± 36 [674, 795] | 0 | 0 |
| `finish_line` | 7.1 ± 1.4 [5.0, 10.0] | 1.4 ± 0.5 [1.0, 2.0] | 0.955 ± 0.011 [0.941, 0.971] | 35.7 ± 7.2 [28.0, 51.0] | 0.0 | 0 | 0 | 0 | 911 ± 113 [774, 1082] | 0 | 0 |
| `finish_line_sqp` | 9.2 ± 1.5 [7.0, 11.0] | 2.0 ± 0.8 [1.0, 3.0] | 0.940 ± 0.009 [0.931, 0.958] | 29.7 ± 1.8 [26.0, 32.0] | 0.0 | 0 | 0 | 0 | 0 | 225 ± 18 [198, 260] | 834 ± 134 [580, 987] |


`terminated`: `duration` everywhere except `slow_opponent_ot_70`, with `wall_collision` in 7 of 10 runs. In that row
laps and times therefore cover shorter runs. Across all 160 runs, including `slow_opponent_70` from 4.4, `planner_errors` is 0, `non_finite` is 0 and
`vel_planner` errors are 0. `SQP failed` counts published empty paths after a failed solve, which is not an `Err`.

**Definition of an overtake**, also embedded in each summary as `overtake_definition`:
- `rel = ego_progress - opp_progress` on unwrapped Frenet s, ground truth, at 40 Hz. L is the track length.
- Target k starts at 0 for an opponent ahead. A pass is armed once `rel < k*L - 0.58` (one car length).
- It **completes** when `rel > k*L + 0.58` and `rel` has stayed above `k*L` for 1.0 s, or until the run ends.
- Falling back within the hold counts as `aborted`. `rel < (k-1)*L - 0.58` counts as `passed_back`.
- **clean:** no opponent contact and no respawn since arming. **in OVERTAKE:** that state when `rel` crossed `k*L`.
- **near line:** ego within 5 m of s = 0 when `rel` crossed `k*L`.

**Other definitions**
- **min gap:** centre distance minus the bridge's collision radius (0.29 + half the obstacle size).
- **id switches:** the true object's associated id (track within 1 m) changed. **continuous** counts only those
  with the previous association at most 0.5 s earlier; the rest are re-acquisitions, which are new tracks by design.
- **near coverage:** fraction of merger ticks with the opponent 0.5-6 m ahead that have an associated track.
  There is no line-of-sight test, so 1.0 is not reachable in principle.
- **first exit:** duration of the first RECOVERY episode that ended.
- **OVERTAKE exit diagnosis:** `states.transitions[].ot_exit` records the avoidance cache at each exit.

**Quantities for the known bugs**

| Bug | Field | Current value |
|---|---|---|
| Recovery exit (SM report 5.1) | `recovery.episodes[]` with `d_at_exit`, `heading_err_at_exit_rad`, `first_exit_s`, `total_s` | Table above; off-line start exits after 1.72 ± 0.03 s |
| Track id switches | `tracking.opponent_id_switches`, `_continuous`, `static_id_switches` | Table above |
| Sector tuner compounding (tools report 5.8) | `sector_tuner.first_samples`, `min_compounding`, `ot_line_ratio`, `gb_cmd_ratio_5s_bins` | See 4.5 |
| Planner errors | `planner_errors`, `planner_error_samples`, `not_ready`, `planners.sqp_failed_solves` | 0 errors; SQP failed solves in the table |
| Wrap around s = 0 | `planners.avoidance_paths_crossing_s0`, `overtakes.crossed_finish_line` | About 90 paths per `finish_line` run, 0 errors |

**CPU time per component.** `Instant` around each call in one thread, 3 runs pinned with `taskset -c 31`. This is
wall time, so it equals CPU time only if the thread is not preempted. **The machine was heavily loaded (load
average 100-110 on 32 cores)**, so p99 values mostly show preemption and should not be read as absolute costs:
for example `recovery` p99 is about 10x its mean here. An earlier run at a lower load (not pinned, load not
recorded) reached 29x real time for `timetrial`. Every summary carries all components in `timing`; timing is
excluded from `outcome`, so determinism can be tested.

| component | rate | `timetrial` mean µs | p99 µs | `slow_opponent_ot` mean µs | p99 µs | share of `ot` |
|---|---|---:|---:|---:|---:|---:|
| `recovery` | 40 Hz | 758.8–1102.3 | 6579.7–12540.6 | 1277.4–1375.3 | 12554.2–13615.2 | 0.427 |
| `bridge_physics_and_scan` | 80 Hz | 357.4–530.4 | 3425.3–9294.9 | 410.6–463.1 | 6295.1–9135.0 | 0.275 |
| `gp_fit` | on message | - | - | 193241.3–248497.4 | 315672.8–451650.0 | 0.090 |
| `lane_change` | 20 Hz | 0.1–0.5 | 0.2–2.3 | 513.2–584.0 | 9457.7–10217.0 | 0.085 |
| `state_machine` | 80 Hz | 0.4–1.2 | 0.9–8.0 | 34.8–49.0 | 161.2–163.7 | 0.028 |
| `sm_recovery_cb_with_vel_planner` | 40 Hz | 44.1–79.1 | 47.6–86.6 | 68.9–81.4 | 113.9–121.3 | 0.023 |
| `scan_overlay` | 40 Hz | 0.8–2.9 | 1.7–8.8 | 66.7–81.3 | 54.7–59.7 | 0.022 |
| `frenet_odom` | 80 Hz | 16.3–22.9 | 14.3–20.8 | 16.4–22.1 | 14.6–15.0 | 0.013 |
| `detect` | 40 Hz | 16.3–22.6 | 16.2–41.7 | 34.0–39.6 | 52.9–54.7 | 0.012 |
| `sm_avoidance_cb_with_vel_planner` | on message | 0.1–0.8 | 0.1–0.8 | 156.9–189.3 | 3065.0–3100.3 | 0.007 |
| `opp_prediction` | 10 Hz | 0.1–0.4 | 0.2–1.3 | 61.6–92.2 | 166.1–206.4 | 0.005 |
| `controller` | 50 Hz | 8.2–19.8 | 9.9–20.9 | 8.6–11.7 | 11.5–12.6 | 0.005 |
| `global_republisher` | 0.5 Hz | 632.9–1460.5 | 9801.7–27957.0 | 259.3–440.1 | 1451.6–13302.4 | 0.002 |
| `ot_interpolator` | 2 Hz | 42.0–301.9 | 14.4–22.3 | 24.0–33.7 | 10.8–11.9 | 0.001 |
| `tracking` | 40 Hz | 0.1–0.4 | 0.2–1.9 | 0.7–1.0 | 4.1–5.7 | 0.000 |
| `opponent_trajectory` | 25 Hz | 0.1–0.7 | 0.3–2.5 | 0.5–1.2 | 3.0–4.6 | 0.000 |
| `sector_tuner` | 2 Hz | 10.7–22.4 | 40.5–66.4 | 10.8–45.4 | 24.2–40.0 | 0.000 |

Realtime factor (3 runs each): timetrial [13.6, 15.4, 10.4] slow_opponent_ot [8.2, 7.4, 7.5]


## 4. Root causes

### 4.1 No overtakes on the shipped map: configuration
`slow_opponent`: 0 overtakes, 172.6 s of 180 s in TRAILING, min gap 2.29 m, no contact. Both `ot_flag` are false
in `maps/f/ot_sectors.yaml`, so `overtake_zones` is empty. The stack does what it is configured to do.

### 4.2 The first overtake waits for about one lap of observation: original design
The first opponent trajectory arrives at about t = 21.7 s, but the first avoidance path only at about 37 s.
`opp_prediction` publishes `force_trailing` true while `lap < 1.0` (`opp_prediction.py:333`), and the lane change planner plans nothing while that is set. `/init_opp_trajectory` could shorten this,
but no launch file or node calls that service. SQP starts earlier (first path at about the first prediction,
21.8 s), since it does not read `force_trailing`.

### 4.3 Most OVERTAKE episodes abort: ported logic with shipped parameters, not an integration fault I could find
In `slow_opponent_ot` (10 runs, 227 exits from OVERTAKE):

| Exit | Count |
|---|---:|
| `check_free_frenet` blocked, branch `dyn/pred` | 163 |
| Blocked, static mode, branch `dyn/nopred` | 29 |
| Path end reached (the successful ones) | 29 |
| Blocked, static mode, branch `dyn/pred` | 6 |

- An exit means the free distance to a predicted opponent position fell below `lateral_width_m` (0.2) on the
  cached path. Most then go to TRAILING with the recovery source.
- Static mode is entered for a *moving* opponent, because `check_static_overtaking_mode` only requires
  `cur_vs < 3`, closing, and a fresh static path. Its path is then blocked within tenths of a second.
- Passes therefore land in few places, set by where the opponent brakes rather than by placement: with lane
  change at s of about 73 (23 of 29) and 51 (6 of 29). SQP passes at about 14, 34 and 74.
- With only sector 0 flagged (seed 1, one run), 44.9 s in OVERTAKE gave 0 passes.

What I did **not** establish: why the check fails at each tick. Candidates are the `overtake_min_closing_mps` clip
in the ttc window (2.5 m/s against a real closing speed near 1 m/s in the traces) and a cache held up to
`hyst_timer_sec` 6 s (ages from 0 to 4.5 s at exit). Those are hypotheses; I tested neither.

### 4.4 Wall crash at 70% speed scale in 7 of 10 runs: a sequence through the state machine, recovery and L1
All 7 crashes follow one sequence on the fast section, with the wall hit at s = 65-70:
1. OVERTAKE on the outer lane at d = 1.09-1.21 and 6.6-7.4 m/s. In seed 2 the opponent is still 5.7 m ahead, so no pass
   is near.
2. The free check blocks the cached path (5 of 7 on `dyn/pred`, 2 on `dyn/nopred`; cache age 2.0-4.5 s). The state goes to
   TRAILING with source RECOVERY (`state_transitions.py:166`).
3. The controller now follows a recovery spline back to the raceline at that speed. Steering commands reach 0.53 rad,
   above the sim's `s_max` of 0.4189, and the car spins. In seed 2 the heading error reaches 2.9 rad within 0.5 s.
4. It hits the wall 0.6-1.4 s after step 2.

In 5 of the 7 runs the heading error passes 0.5 rad within 0.2 s of step 2. In seeds 4 and 5 it had already passed 0.5 rad
earlier in the 3 s window, during the lane change at about 3 m/s, and I did not look further at those two.

Seed 2's trace also shows SM report bug 5.1 in action: the state returns to GB_TRACK with a heading error of -2.47 rad.
That is not the cause of the crash, which was already under way, but it is a concrete case of the unchecked heading.

**The `ot_flag` override is a precondition.** At the same 70% with shipped flags (`slow_opponent_70`, `results/race/`):
0 crashes in 10 runs, 7 laps each, 170 s in TRAILING. So the shipped configuration does not hit this in these runs.

Attribution: the state sequence comes from code with open-loop parity against Python, and I found no integration fault.
But this was **not reproduced on the original**, so I cannot say the original crashes here. The effect of latency was not
tested. At 70% there are also 0 completed passes in the runs that survive; I did not establish why.

### 4.5 Sector tuner compounding reproduced: bug in the original, preserved
`timetrial_scaled` (scaling 0.9) publishes ratios 0.9, 0.81, 0.729, 0.6561 at t = 2.0-3.5 s, then 0.9 from t = 4.0, when
the second `/global_waypoints` ends the aliasing. `min_compounding` is 0.729. Two effects:
- The first lap is slower: lap 1 minus lap 2 is 0.49 s here against 0.21 s at scaling 1.0 (one comparison; the extra
  0.28 s is an inference, as there is no fixed version to compare with).
- **New finding:** `/global_waypoints/overtaking` keeps the compounded speeds for the rest of the run
  (`ot_line_ratio` 0.810, where 0.9 is expected), because the interpolator only reinterpolates on a parameter event.
  Its effect on driving was not measured: the state machine reads those speeds only in its fixed-line branch.

The sequence length depends on timer phase, so a real run may differ by a tick. At the shipped scaling of 1.0 the
ratio stays 1.0.

### 4.6 Recovery path use during TRAILING: a threshold close to the tracking error
`slow_opponent` spends about 33 s of its 173 s TRAILING on the recovery source, with no state change to show it
(`states.source_time_s`, seed 1). Being "close" needs `|d| < 0.05`, while L1's error on the raceline is 0.037 mean and
0.096 max in `timetrial`. Whether this hurts is not established. It matters when reading RECOVERY numbers: a fix to the
exit test will move this as well.

### 4.7 Integration faults found and fixed in this crate
- Timers first fired at t = 0 rather than after one period, which made the car start 2 s early. Fixed before the results
  above were produced.
- I found no other integration fault. One cross-check: `timetrial` best lap is 18.275 s against 18.2625 s for the
  controller-only run in `results/rust_timetrial.json`, on the same line and simulator.

## 5. What remains unverified or unfinished

- **No closed-loop comparison with the original.** This is the largest gap: sections 4.3 and 4.4 are behaviour of the port.
- **Nothing ran on ROS:** no QoS, executor, latency or timer jitter. Results may change with real latency; none was simulated.
- **`finish_line` does not make the pass itself cross s = 0.** About 90 avoidance paths per run span the line and the
  planners take them without error, but the ego gets alongside at s of about 73, about 4.7 m before it, and the pass
  completes before the line. Placement does not move this, because trailing locks the gap during the required lap of
  observation and the pass point follows the opponent's braking. I did not find a setup without changing more of the
  scenario, so wrap-around of a pass in progress is only partly exercised. SQP's reported wrap `ValueError` (overtake
  report, `sqp_avoidance_node.py:404`) was never triggered: 0 errors in 20 SQP runs.
- **Seeds have limited reach** (section 3). The timetrial distribution is degenerate, so a before/after there is a single
  deterministic comparison.
- **Only map `f`,** one opponent, a kinematic opponent with a 0.2 m box (the launch default), which perception reports
  as 0.3 m through `min_size_m`. A real car's footprint and a physics-driven opponent are not covered.
- **Opponent contact was never exercised:** 0 contacts in all runs, so `respawn` and the `contact` flag on a pass have run
  on no real case. Lowest min gap was 0.09 m (`slow_opponent_ot_sqp`).
- **FTGONLY** ran only through a forced zone with no opponent (10 runs, one lap each at about 2 m/s, no wall hit).
  `ftg_active` stays false as shipped, so the trailing-timer route was not exercised.
- **START** ran only in `late_start`, from one pose. Boost after `/save_start_traj` is wired, but its effect was not measured.
- **CPU figures** are from a loaded machine. Repeat them on an idle one before comparing p99 across versions.
- **Determinism** was checked within a process, across thread counts, and across two processes (one scenario, 70 s), on
  this machine and build only.
- `opponent_near_coverage` has no line-of-sight test, and overtake detection samples at 40 Hz.
- `cargo fmt` reformatted `src/bin/timetrial.rs` and `src/timetrial.rs`, with no logic change; `closed_loop_parity` still passes.

## 6. Reproduce

```
CARGO_TARGET_DIR=target/unicorn-stack cargo test --release -p unicorn-stack
CARGO_TARGET_DIR=target/unicorn-stack cargo build --release -p unicorn-stack --bin race
R=target/unicorn-stack/release/race
$R --list
$R --scenario slow_opponent_ot --seed 1 --trace /tmp/trace.csv        # full JSON, 40 Hz CSV
$R --scenario slow_opponent_ot --seeds 1..11 --jobs 8 --out out.json  # distribution and each run
$R --scenario slow_opponent_ot --opp-speed-scale 0.7 --seed 2         # the crash
taskset -c 31 $R --scenario timetrial --seed 1 --out t.json           # timing: --jobs 1, pinned
```

Options: `--ot-planner lane_change|sqp`, `--ot-flag SECTOR[:END]`, `--sector-scaling X`, `--only-ftg SECTOR`,
`--opp-speed-scale X`, `--opp-s S`, `--ego-s S`, `--static S:D`, `--box-noise STD`, `--placement-jitter M`, `--no-noise`,
`--duration S`. Results used in this report are in `results/race/`.

Tests (`tests/race.rs`, all passing; none was loosened to pass):
- Determinism with noise and the opponent, with SQP, with box noise, and across thread counts; a different seed changes the run.
- Timetrial completes at least 2 laps, each in 17.5-19.5 s, with `|d| < 0.2`, no contact, no errors, no state change.
- The opponent reaches the tracker with near coverage above 0.8, and causes TRAILING.
- A static obstacle is passed without contact. An off-line start leaves RECOVERY within 10 s.
- The compounding metric agrees with its samples. Map files stay unchanged and overrides are reported.

These bounds were set from this port's own measured values, plus the controller-only lap time, so they catch regressions. They do not
show agreement with the original.

## 7. Fix evaluation

### 7.1 Wiring

`race --fixes a,b,c` (also `all` or `none`) sets each `fix_*` flag in the crate's params struct.
`outcome.active_fixes` lists the flags in force, and an unknown name is an error. These flags are wired:

| Flag | Where it lands in `race` |
|---|---|
| `fix_heading_check` | `StateMachineParams` |
| `fix_sector_compounding` | `SectorTuner::with_fixes` |
| `fix_ttl_dynamic`, `fix_invalid_position`, `fix_static_flag` | `TrackerParams` |
| `fix_sqp_wrap`, `fix_sqp_obs_alias`, `fix_sqp_desired_dd`, `fix_sqp_consecutive_constraint` | `SqpParams` |
| `fix_lane_prediction_mutation`, `fix_lane_gap_average` | `LaneChangeParams` |
| `fix_waypoint_sync` | `UpdateWaypointsParams` |
| `fix_recovery_smooth` | `RecoveryParams` |
| `fix_gp_sanity`, `fix_gp_var_align`, `fix_gp_prune` | `gaussian_process_opp_traj::Params` |
| `fix_lap_count_gap` | `opponent_trajectory::Params` |
| `fix_scan_range_max` | Scan `range_max` of 10 instead of 30. `race` builds the `LaserScan` itself, so the flag is applied there, as `GymBridge` would apply it |
| `fix_l1_brake_rate`, `fix_l1_lateral_limit`, `fix_l1_min_lookahead` | New in `unicorn-control`, see 7.4 |

Flags that cannot change `race`, so they were not wired:
- The PF flags: localization is ground truth here.
- `fix_publish_tf`, `fix_obstacle_row`: with the raycaster on, both only affect display.
- `fix_dynamic_obstacle_lidar`: no `/dynamic_obstacle_state` publisher in this launch.
- `fix_lap_accumulators`: `lap_analyser` is not run.
- `fix_velocity_feedback` and the other tool flags: their nodes are not in the launch.

**Flags off is unchanged.** The test `flags_off_reproduce_the_results_from_before_the_flags` pins the trajectory hashes
from `results/race/` produced before any flag existed: `timetrial` 60 s and `slow_opponent_ot` 180 s. In addition, 7
scenarios × 3 seeds were compared hash by hash against the earlier JSON, and all were identical.

**New metrics for this evaluation**, all in `outcome`:
- `overtakes.attempts` / `attempts_aborted`: an OVERTAKE episode is aborted if, while it lasted, the ego neither got
  alongside the opponent nor passed a static obstacle. An episode of one tick counts too, so this measures chattering.
- `attempts_aborted_fast`: aborted at 5 m/s or more with `|d|` of 0.5 m or more, the precondition of the crash.
- `states.false_trailing_entries` / `false_overtake_entries`: entries with no published track within 1 m of a true object
  inside the interest horizon, i.e. caused by a ghost or a false track.
- The 40 Hz trace (`--trace`) gains the sim's actual steering, yaw rate, slip angle, L1 distance, `curvature_waypoints`,
  and the requested lateral acceleration.

### 7.2 Method

- **Seeds:** 10 per cell (1..10), the same seeds and settings for every flag.
- **Scenarios:**
  - `timetrial`, `timetrial_scaled`, `recovery`, `static_obstacle`
  - `slow_opponent` (shipped flags)
  - `slow_opponent_ot` at 50, 60 and 70% (`ot50`, `ot60`, `ot70`), and `ot60_scaled` (sector scaling 0.9)
  - `finish_line`
  - SQP versions: `ot50_sqp`, `ot60_sqp`, `ot70_sqp`, `finish_line_sqp`
- **Cells:** each flag alone on every scenario where it can act (164 cells), then six sets on all 14 scenarios.
- **Statistics:** paired by seed. Exact sign-flip permutation test on the per-seed differences (1024 sign patterns),
  two-sided, marked significant at p < 0.05. With about 200 comparisons, around 10 false positives are expected at that
  level, so a lone significant cell is weak evidence.
- **Chaos reference (`null` rows):** the opponent's start is moved by 1 mm. This shows how much any small perturbation moves
  each metric. For example `ot60_sqp` aborted attempts went 16.5 → 24.8 from that alone, `ot70` laps 3.7 → 4.6, `ot60`
  aborted 19.8 → 18.7, all not significant. Effects of that size are within noise.
- **Deterministic scenarios:** in `timetrial` the 10 seeds give one trajectory (section 3), so any change there is
  deterministic: it shows as p = 0.002 with all 10 pairs moving the same way. It is a single measurement, not a distribution.
- **Data:** full tables are in `results/race/fix_matrix/PAIRED.md`. The raw cells, with transitions and timing stripped, are
  `results/race/fix_matrix/<scenario>__<flag>.json`; `matrix.py` and `paired.py` there rebuild them.

### 7.3 Results per flag

"=" means bit-identical trajectories on every seed of every scenario tried. "Within noise" means no significant paired
change and effects no larger than the null rows.

| Flag | Result |
|---|---|
| `fix_heading_check` | Bit-identical in timetrial, recovery, static, `slow_opponent` and `finish_line_sqp`. Elsewhere within noise: `ot70` wall crashes 7 → 8 (1+/0−). In `recovery` the exit happens at a heading error of about 0.03 rad, well under 20°, so the check never binds. The one case in this report where it would have bound, the -2.47 rad GB_TRACK entry in 4.4, comes *after* the spin. **No measured effect.** |
| `fix_sector_compounding` | `timetrial_scaled` mean lap 20.47 → 20.34 s, best lap 20.22 → 20.24 s (deterministic; lap 1 is faster, a later lap 0.02 s slower). `ot60_scaled` overtakes 1.8 → 2.0 (2+/0−, not significant). Bit-identical at the shipped scaling 1.0. **Small measured benefit, no cost.** |
| `fix_ttl_dynamic` | **Id switches down a lot:** `ot70` 13.6 → 3.8, `ot70_sqp` 10.9 → 3.8 (continuous 1.9 → 0.0), `finish_line_sqp` 9.2 → 6.3, `slow_opponent` 2.0 → 1.1 (all significant). **The ghost cost shows:** false TRAILING entries 0 → 0.3 per run in `ot70` and `ot50_sqp`, false OVERTAKE 0 → 0.2 in `ot50_sqp`; `finish_line_sqp` aborted attempts 12.4 → 27.1 (significant). Wall crashes and overtakes within noise. **Mixed:** better tracks, more ghost-driven decisions. |
| `fix_invalid_position`, `fix_static_flag` | = (they change only `/tracking/raw_obstacles`, which nothing reads, as the perception report predicted). |
| `fix_sqp_wrap` | 0 planner errors with it off as well in all 40 SQP runs, so the wrap error it fixes never occurred here. Within noise; bit-identical in `ot50_sqp`. **No measured effect.** |
| `fix_sqp_obs_alias` | = on all 4 SQP scenarios. |
| `fix_sqp_desired_dd` | Within noise everywhere. `ot60_sqp` aborted 16.5 → 10.8 (n.s.), recovery time 1.27 → 0.57 s (significant, one cell). The recorded-input result in the overtake report (152 → 141 successes) is not visible in closed loop either way. **No measured benefit.** |
| `fix_sqp_consecutive_constraint` | Overtakes slightly down: `ot50_sqp` 3.9 → 3.6 (1+/4−), `ot60_sqp` 2.9 → 2.6 (0+/3−), not significant. **No benefit, a possible small cost.** |
| `fix_lane_prediction_mutation` | Within noise everywhere. |
| `fix_lane_gap_average` | **Largest behaviour change.** Aborted attempts down sharply (`ot60` 19.8 → 11.9, `finish_line` 27.1 → 17.8, `ot70` 40.8 → 5.5, significant), aborted-fast down (`ot60` 1.5 → 0.4). Overtakes up in `finish_line` 2.1 → 3.0 (7+/2−, n.s.) and `ot60` 2.9 → 3.2. **But at 70% the crash comes earlier:** wall crashes 7 → 10 of 10 (3+/0−), laps 3.7 → 1.1 (significant). Also id switches up (`ot60` 7.6 → 11.2), min gap down (0.26 → 0.20 m), and one wall crash at 50% that had none. **Not safe alone.** |
| `fix_waypoint_sync` | = on every scenario (10 cells). `/global_waypoints_updated` reaches only the predictor and SQP, and the seam waypoint did not change their output. |
| `fix_recovery_smooth` | = (default `smooth_len` 1.0, as the planner report says). |
| `fix_gp_sanity`, `fix_gp_prune`, `fix_lap_count_gap`, `fix_gp_var_align` | Within noise everywhere. `fix_gp_var_align` is bit-identical on both of its cells, and `fix_lap_count_gap` on 6 of its 9. The prediction-accuracy gains in the prediction report do not show in these race metrics, because the predictor here sees an opponent that drives the raceline cleanly. **No measured effect.** |
| `fix_scan_range_max` | Within noise; bit-identical in timetrial and static. |
| `fix_l1_lateral_limit` | **Removes the 70% crash:** `ot70` 7/10 → 0/10 (0+/7−, p = 0.016), laps 3.7 → 7.0. Bit-identical in `timetrial`, `recovery` and `slow_opponent`, so it never binds on the raceline. Elsewhere within noise. See 7.4. |
| `fix_l1_brake_rate` | **Does not prevent the crash:** `ot70` 7 → 9/10. **Faster laps:** timetrial best lap 18.27 → 18.19 s (deterministic), because the car brakes later. Alone it is within noise elsewhere. The `all` set, which includes it, loses laps in `finish_line` (7.4 → 5.9, significant), but I did not isolate which flag causes that. **Not recommended.** |
| `fix_l1_min_lookahead` | Crash not prevented (`ot70` 7 → 8/10 at the 0.3 s default; 0/10 only at 0.5 s, see 7.4). Small deterministic lap-time gain (18.27 → 18.25 s). **Not recommended at 0.3 s.** |

### 7.4 The 70% crash: mechanism and mitigation

**What happens at the moment of the spin** (seed 2, 40 Hz trace; δ is the sim's actual steering after its rate and
`s_max` limits; ay is `v² tan δ / L`, the lateral acceleration the steering asks for):

| t | state / source | v | cmd v | cmd δ | δ | L1 | curv | ay | yaw rate | slip | heading err |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 46.65 | OVERTAKE / OVERTAKE | 6.67 | 7.41 | -0.01 | +0.01 | 2.73 | 0.03 | +2 | -0.1 | +0.00 | +0.01 |
| 46.70 | TRAILING / RECOVERY | 6.85 | 3.40 | -0.25 | +0.01 | 2.49 | 0.08 | +2 | -0.1 | +0.00 | +0.00 |
| 46.75 | TRAILING / RECOVERY | 6.38 | 3.08 | -0.29 | -0.07 | 2.29 | 0.09 | -8 | -0.4 | +0.01 | -0.01 |
| 46.80 | TRAILING / RECOVERY | 5.90 | 2.84 | -0.39 | -0.23 | 1.69 | 0.17 | -24 | -2.5 | +0.03 | -0.08 |
| 46.85 | TRAILING / RECOVERY | 5.43 | 2.75 | -0.42 | -0.39 | 1.23 | 0.26 | -36 | -6.1 | +0.13 | -0.29 |
| 46.90 | TRAILING / RECOVERY | 4.95 | 2.76 | -0.18 | -0.43 | 0.70 | 0.43 | -34 | -9.6 | +0.32 | -0.69 |
| 46.95 | TRAILING / RECOVERY | 4.48 | 2.85 | +0.33 | -0.35 | 0.70 | 0.44 | -22 | -11.7 | +0.55 | -1.23 |
| 47.00 | TRAILING / RECOVERY | 4.00 | 1.89 | +0.53 | -0.19 | 0.79 | 0.38 | -9 | -11.3 | +0.74 | -1.82 |

**Mechanism:**
1. **The path switches at full speed.** OVERTAKE aborts on the outer lane, so the local path becomes a recovery spline back
   to the raceline, with \|kappa\| up to 0.70 1/m. The TRAILING speed law drops the speed command from 7.4 to 3.4 m/s in one
   tick, and the sim brakes at its limit (`a_max` 9.51 m/s²).
2. **L1 collapses.** `l1_distance` subtracts `curvature_factor * curvature_waypoints * v²`. With the recovery spline's
   curvature at about 6 m/s, that term drives L1 from 2.5 m to its floor `t_clip_min` = 0.7 m within 0.2 s. Pure pursuit
   with a 0.7 m lookahead at 5-6 m/s asks for 0.4 rad of steering.
3. **The steering asks for 3-4 g.** The sim's actual steering reaches its limit (about 0.42) while the car is still at
   5.4 m/s. The requested lateral acceleration is 36 m/s², against `mu * g` of about 10.3 m/s².
4. **The tyre model does not saturate, so the car spins instead of sliding wide.** The gym single-track model has linear
   tyres. Hard braking moves load off the rear axle, and that makes the yaw mode unstable. From the linearized model at the
   sim's parameters, braking beyond `a_crit` gives a positive eigenvalue:

   | v (m/s) | 4 | 5 | 6 | 7 | 8 | 9 |
   |---|---:|---:|---:|---:|---:|---:|
   | a_crit (m/s²) | -10.3 | -7.9 | -6.3 | -5.2 | -4.4 | -3.8 |
   | max real eigenvalue at -9.51 m/s² (1/s) | -0.9 | 1.9 | 3.9 | 5.4 | 6.6 | 7.5 |

   Yaw rate reaches -11.7 rad/s and the slip angle 0.8 rad.
5. **The 0.53 rad command is a symptom.** It appears at t ≥ 46.95, after the heading error is already past 1 rad, and it is
   counter-steer. The command clip of 0.53 against `s_max` of 0.4189 (the sim saturates at that) is not the cause.

**Mitigations tried** (`ot70`, 10 seeds, 180 s; `results/race/fix_mitigation/`). Each is a new flag in
`unicorn_control::l1::L1Params`, default off, with a numeric parameter. The shipped `controller.yaml` leaves them off, so
`closed_loop_parity` and the control crate's tests pass unchanged. `crates/unicorn-control/tests/fixes.rs` checks the failing
input off and on for each.

| Variant | Wall crashes | Laps | Overtakes |
|---|---:|---:|---:|
| none | 7/10 | 3.7 | 0 |
| `fix_l1_brake_rate`, 2 / 4 / 6 m/s² | 8 / 9 / 10 of 10 | 3.6 / 2.6 / 1.9 | 5 / 0 / 0 |
| `fix_l1_lateral_limit`, 10.3 m/s² (`mu * g`, default) | **0/10** | 7.0 | 0 |
| `fix_l1_lateral_limit`, 6 m/s² | **0/10** | 7.0 | 0 |
| `fix_l1_min_lookahead`, 0.3 s (default) / 0.5 s | 8/10 / **0/10** | 3.6 / 7.0 | 0 |
| `fix_l1_brake_rate` 4 + `fix_l1_lateral_limit` | 0/10 | 7.0 | 0 |
| `fix_heading_check` | 8/10 | 3.6 | 0 |

- **Limiting braking alone made it worse.** With less braking the car reaches the recovery bend faster, and the steering
  demand is the same, so the brake instability is an amplifier rather than the trigger.
- **What removes the crash is bounding the steering demand,** either directly (`fix_l1_lateral_limit`) or through a longer
  lookahead (0.5 s).
- **I chose `fix_l1_lateral_limit` at `mu * g`** because its value comes from the vehicle parameters rather than from tuning
  on this scenario. It is also bit-identical on the raceline (timetrial, recovery), so it changes nothing where steering
  stays within grip.

Its known risks:
- It caps steering at speed, so a path that needs more than `mu * g` is followed wider than planned. That is what a real
  car would do anyway, but the planner does not know.
- The limit uses the shipped `mu` of the SIM dynamics. On the car the right value is the real grip, which I have not measured.
- It clips after the rate limit, so the controller's stored steering angle is the clipped one.
- The 0.5 s lookahead variant also worked, but the value came from a sweep, so I did not pick it.

### 7.5 Why the in-process race crashed 7/10 against 1-2/10 on ROS

`results/race/fix_ros_diff/`, all `ot70` with 10 seeds:

| Change towards the ROS bench (`ros/bench_crash.sh`) | Wall crashes |
|---|---:|
| In-process as in sections 3-4: opponent 12 ± 0.5 m ahead, 180 s | 7/10 |
| Same, 100 s | 6/10 |
| **Opponent 25 ± 0.5 m ahead (as `--spawn-s 25`), 120 s** | **3/10** |
| Same, opponent lookahead 1.0 m (the bench helper) | 3/10 |
| 12 m, 10 ms command delay / 20 ms command delay | 5/10 / 4/10 |
| 25 m, 10 ms delay | 5/10 |
| 25 m, `fix_l1_lateral_limit` | **0/10** |
| 25 m, opponent lookahead 1.0, 120 s, **20 seeds**, flags off: 0 / 10 / 20 ms delay | 5/20 / 9/20 / 6/20 |
| Same, `fix_l1_lateral_limit`: 0 / 10 / 20 ms delay | 0/20 / 1/20 / 0/20 |
| ROS bench: Python / Rust (lead, 10 reps each) | 1/10 / 2/10 |

- **The main difference is setup, not the stack.** The in-process scenario puts the opponent 12 m ahead. The bench spawns it
  25 m ahead after a 20 s startup, and counts 100 s, which is about 96 s of driving. With the bench's placement the in-process
  rate is 3/10, every crash before 94 s of driving. Against the bench's pooled 3/20, Fisher's exact test gives p of about 0.37:
  not distinguishable at these sample sizes.
- **Same mechanism.** The 3 in-process crashes at 25 m have it, preceded by repeated OVERTAKE/TRAILING flips, as the bench saw.
  Seed 1 crashes at 93.4 s, about the bench's 111 s minus its 20 s startup.
- **Latency and the opponent controller do not explain it:** adding 10-20 ms of command delay and using a 1.0 m opponent
  lookahead do not lower the rate in a way distinguishable from noise.
- **The steering limits are the same in both** (the controller clips at 0.53, the sim at 0.4189), and per 7.4 that clip is not
  the cause.
- **Why the bench's crashes cluster at one time:** with a fixed spawn and no placement jitter, ROS runs differ only by timing
  noise, so they repeat the same lap. My seeds move the opponent's start by up to ±0.5 m, which spreads the crashes over laps 2 to 5.

### 7.6 Sets on all 14 scenarios

Details are in `PAIRED.md`. Sets:
- `rec` = `fix_l1_lateral_limit` + `fix_sector_compounding`
- `rec_gap` = `rec` + `fix_lane_gap_average`
- `rec_ttl` = `rec` + `fix_ttl_dynamic`
- `rec_neutral` = `rec` + the nine flags with no measured effect
- `provisional` = `ros/config/fixes_recommended.yaml` as first proposed
- `all` = all 21 flags

| Set | Wall crashes, all 140 runs | `ot70` crashes | `ot70` laps | `finish_line` overtakes | `finish_line` aborted attempts | `ot60` id switches | Min gap `ot60` (m) | Timetrial best lap (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| off | 8 | 7/10 | 3.7 | 2.1 | 27.1 | 7.6 | 0.26 | 18.27 |
| `rec` | **0** | **0/10** | **7.0** | 2.1 | 24.7 | 7.3 | 0.29 | 18.27 (=) |
| `rec_gap` | **0** | **0/10** | **7.1** | 3.1 (8+/2−, n.s.) | **16.1** | **11.1** | **0.20** | 18.27 (=) |
| `rec_ttl` | 1 | 1/10 | 6.5 | 2.1 | 31.4 | **5.4** | 0.29 | 18.27 (=) |
| `rec_neutral` | 1 | 1/10 | 6.8 | 2.1 | 25.5 | 6.6 | 0.29 | 18.27 (=) |
| `provisional` | **14** | **10/10** | **1.3** | 2.7 | **16.7** | **10.9** | 0.23 | 18.27 (=) |
| `all` | 0 | 0/10 | 7.0 | 1.6; laps **7.4 → 5.9** | 23.5 | 7.1 | 0.20 | **18.16** |

There were no opponent or static-obstacle contacts and no planner errors in any of the 840 set runs.
- **`provisional` is worse than flags off.** `fix_lane_gap_average` without the steering limit makes the 70% crash happen
  every time and earlier, and it adds 3 crashes in `ot60_scaled`.
- **`all` drives faster** (consistent with `fix_l1_brake_rate`'s single-flag result) and loses laps in `finish_line`.
- **`rec_gap` is the only set that raises overtaking:** fewer aborts, and more passes in `finish_line` and `ot60_scaled`
  (2.7 vs 1.8, 6+/0−). Its costs are more id switches and a 0.06-0.11 m smaller minimum gap.

### 7.7 Recommendation

**Recommended set: `fix_l1_lateral_limit`, `fix_sector_compounding`.**
- These are the only flags with a measured benefit and no measured cost. In-process the crash goes from 7/10 to 0/10, and the
  scaled first lap is 0.13 s faster. Everything else they touch is bit-identical.
- **The ROS validation (7.8) did not confirm the crash benefit.** The ROS crash rate stayed at 2/10 because the remaining ROS
  crash is a low-speed weave the flag does not address. So `fix_l1_lateral_limit` is recommended as harmless, and as a fix for
  the high-speed spin mechanism only. It is **not an improvement in the ROS crash rate.**
- I wrote the set into `ros/config/fixes_recommended.yaml`, keeping `fix_lap_accumulators` (lap statistics only), and copied
  that one file to `ros/.install/share/unicorn_nodes/config/`. Nothing else under `ros/.install` was changed.

**Candidate, not recommended yet: `fix_lane_gap_average` together with the steering limit.** It raises overtaking in this
scenario and never crashed with the limit on, but it narrows the minimum gap and raises id switches. I would only enable it
after a ROS check.

**Not recommended on these measurements:**
- `fix_l1_brake_rate`, `fix_l1_min_lookahead` at 0.3 s.
- `fix_sqp_consecutive_constraint`: possible small loss of overtakes.
- `fix_ttl_dynamic`: ghost-driven entries, and more aborts with SQP, against fewer id switches. It is a trade-off for you to
  decide, not a clear improvement.
- `fix_lane_gap_average` alone.

**No measured effect, so neither recommended nor rejected:**
- `fix_heading_check`, `fix_sqp_wrap`, `fix_sqp_obs_alias`, `fix_sqp_desired_dd`, `fix_lane_prediction_mutation`
- `fix_waypoint_sync`, `fix_recovery_smooth`, the four GP and lap-count flags, `fix_scan_range_max`
- `fix_invalid_position`, `fix_static_flag`

Their correctness arguments in the crate reports stand, but this race cannot show a benefit. For the SQP and GP flags that is
because their failing inputs (wrap errors, sparse or dirty opponent data) do not occur here.

### 7.8 ROS validation of the recommended set

Setup: `ros/bench_crash_fixes.sh`, the same as the lead's `ros/bench_crash.sh`, with `fixes:=recommended`. That is map `f_ot`,
opponent spawned 25 m ahead driving pure pursuit at 0.7 × raceline speed, 20 s startup, 100 s, `simple_mux_node`. The set was
`fix_l1_lateral_limit`, `fix_sector_compounding` and `fix_lap_accumulators`. Results are in `results/ros_scale/`.

| Run | Wall crashes | Crash times (s) | Mean laps |
|---|---:|---|---:|
| Python, no fixes (lead) | 1/10 | 112.1 | 3.9 |
| Rust, no fixes (lead) | 2/10 | 110.9, 111.2 | 3.8 |
| **Rust, `fixes:=recommended`** | **2/10** | 111.4, 84.6 | 3.7 |
| Rust, `fixes:=recommended`, extra reps recorded as bags | 1/7 | 84.6 (rep 7) | |

**The flag does not remove the crash on the ROS graph:** 3/17 with it against 2/10 without, Fisher p = 1.0. In-process at the
same placement it went from 20/60 to 1/60 (0, 10 and 20 ms command delay pooled, p = 4e-6).

**The flag is active on ROS.** A bag of `/vesc/high_level/ackermann_cmd` and `/car_state/odom` from a full run
(`bag_fixrec_1`) has 5643 commands. None is above the limit, and the largest ones sit exactly on it, for example 0.070 rad at
6.86 m/s and 0.054 rad at 7.81 m/s in TRAILING. So the high-speed steering demand of 7.4 does occur on ROS and is clipped there.

**The ROS crash with the flag is a different failure.** The crash recorded in `bag_fixrec_7` (84.6 s, s = 63.6 on the
recovery section) runs at 2-4 m/s:
1. The car is more than `AEB_thres` (0.5 m) off its path, so the controller commands 2.0 m/s.
2. It weaves, with steering at the 0.53 clip and a heading error of up to 0.85 rad.
3. It drives into the wall on the right, where `d_right` is 0.58 m, at 3.9 m/s and nearly aligned with the track.

That is neither the spin of 7.4 nor anything the lateral limit acts on: the requested lateral acceleration stays under 12 m/s²,
mostly under the limit, because the speed is low. I have no traces of the two crashes in the 10-rep runs, so I cannot say which
mechanism they were.

**The one in-process crash left with the flag** (of 60 runs, `latency_s25/lat_d10`, seed 1) is a third case. At 7.3 m/s the
TRAILING speed law commands 0 after an OVERTAKE abort, and the car spins under full braking with its steering already limited
to 0.11 rad. That is the braking yaw instability of 7.4 acting alone. `fix_l1_brake_rate` + `fix_l1_lateral_limit` together
gave 0/10 in the mitigation sweep, but that pair was not run on ROS.

### 7.9 Unverified

- **Single sim, single map,** opponent driving the raceline cleanly. The flags that target bad data (GP, SQP wrap, tracking)
  are under-tested by construction.
- **The steering-limit result depends on the gym's linear-tyre model.** A real car would slide wide rather than spin, so the
  crash rate on a car is unknown. So is the effect of the limit there, and the right `mu`.
- **The lane-gap trade-off was not run on ROS,** and neither was the brake-rate + lateral-limit pair.
- **The ROS crash mechanism is known for one run only** (`bag_fixrec_7`): a low-speed weave under the `AEB_thres` slowdown.
  None of the flags targets it, and the ROS crash rate with the recommended set equals the rate without it.
- **Multiple comparisons:** about 200 paired tests at p < 0.05. Single significant cells without a consistent pattern across
  scenarios (for example `fix_sqp_desired_dd`'s recovery time) should not be trusted.
- **ROS parameter path:** confirmed for `fix_l1_lateral_limit` from the commands it shapes (7.8), and for
  `fix_sector_compounding` with `ros2 param get`. `controller_manager` exposes no parameter services, so the controller flag
  cannot be queried directly.
