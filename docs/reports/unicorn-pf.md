# unicorn-pf

Particle filter, range_libc ray marching and `RaycastEngine`, without ROS.

## 1. Ported

| Original | Lines | Rust module |
|---|---:|---|
| `state_estimation/particle_filter/particle_filter/particle_filter.py` | 781 | `filter.rs`, `params.rs`, `sensor_model.rs` |
| `state_estimation/particle_filter/particle_filter/utils.py` (`map_to_world`, `world_to_map`, `CircularArray`) | 190 | `utils.rs` |
| `creating_autonomous_car/slam/particle_filter/particle_filter/particle_filter.py` | 730 | `filter.rs` (`OdomModel::PoseDelta`) |
| `race_utils/raycaster/range_libc/includes/RangeLib.h`: `DistanceTransform`, `RangeMethod`, `RayMarching` (the file is 2077 lines; about 270 are in scope) | 2077 | `range_lib.rs`, using `unicorn_sim::map::distance_transform` |
| `race_utils/raycaster/range_libc/pywrapper/range_libc_pybind.cpp`: OMap constructors | 257 | `range_lib.rs` |
| `race_utils/raycaster/raycaster.py` (`rm` backend, `scan`, `calc_range_repeat_angles`, `scan_with_dynamics`, `load_map_yaml`) | 242 | `raycaster.rs` |
| `nav2_map_server` trinary loading, as the filter receives the map | n/a | `map.rs` |
| Random source | n/a | `rng.rs` (`ChaChaPfRng`; `ReplayRng` for parity tests) |

Evaluation tools: `examples/pf_eval.rs`, `examples/ray_bench.rs`, `baseline/eval_pf_localization.py`,
`baseline/eval_pf_closed_loop.py`, `baseline/bench_range_libc.py`, `baseline/compare_backends.py`.
The fixture stubs are in `baseline/ros_stubs.py`; `baseline/build_range_libc.sh` builds the real
range_libc out of tree with the flags of its `setup.py`.

### How the two filters differ

`diff` of the two source trees shows that `utils.py`, the launch file and the algorithm are the same.
`particle_filter.py` differs in the following, and one struct serves both with the settings below.

| Topic | unicorn-racing-stack | creating_autonomous_car | In the port |
|---|---|---|---|
| Update trigger | `lidarCB` (every scan) | `odomCB` (every odometry message); `self.update()` is commented out in `lidarCB` | `OdomModel::Velocity` / `PoseDelta` |
| Motion input | Twist `[vx*dt, 0, wz*dt]` over the scan interval | Body-frame delta between odometry poses | Same selector |
| Start condition | No odometry needed | `odom_initialized` after the second odometry message | Same selector |
| Published pose | base_link, through a `base_link -> laser` TF lookup | laser | Call `set_base_to_laser` or not |
| Scan subscription QoS | `qos_profile_sensor_data` | depth 1 | Node layer |
| `pf.yaml` | 2000 particles, `rm`, variant 2, `motion_dispersion_y: 0.05` | 4000 particles, `pcddt`, variant 2, `motion_dispersion_y: 0.025` | Params from yaml |

What creating_autonomous_car still needs: its `pf.yaml` selects `pcddt`, which is not ported, so
`ParticleFilter::new` returns `ParamError::UnsupportedRangeMethod` instead of silently switching
method. Either set `range_method: rm` there or port CDDT. These are not interchangeable: on map `f`,
`pcddt` with `theta_discretization: 112` differs from `rm` by a mean of 0.28 m, p95 0.80 m, p99 6.9 m
(`baseline/compare_backends.py`), and it returned ranges above the 10 m limit, which I did not
investigate. I measured no localization accuracy for creating_autonomous_car on `pcddt` or `rm`; only
replay parity of its odometry path on `rm` (section 3).

## 2. Not ported

- **Other range_libc backends**: `bl`, `cddt`, `pcddt`, `glt`, `rmgpu`, and `RaycastEngine`'s `lut`.
  The brief scoped the RM backend. `rangelib_variant: 4` with `rm` keeps the original's behaviour (logs
  and skips the measurement update); with CDDT it is unavailable.
- **Debug output**: `/pf/viz/*` message construction, `fine_timing` logs, `Utils.Timer`, the
  iterations-per-second log. `fake_scan()` and `viz_particles()` provide the data for the viz topics.
- **Locks**: `state_lock` and its "Concurrency error avoided" branch. `&mut self` rules out the race;
  a multi-threaded node must serialize calls itself.
- `Utils.map_to_world_slow`, `world_to_map_slow`, `rotation_matrix`, pose message helpers: not needed
  outside the message layer. The ROS 2 node layer itself comes later, by design.
- `deprecated/`, `RaycastEngine.save_lut/load_lut`, the benchmark and example scripts.

Unfinished: nothing in scope. `cargo test -p unicorn-pf` passes.

## 3. Verification

Reproduce with `baseline/build_range_libc.sh`, then
`baseline/.env/bin/python baseline/gen_unicorn_pf_fixtures.py [--big FILE]` and
`CARGO_TARGET_DIR=target/unicorn-pf [PF_BIG_RAYS=FILE] cargo test --release -p unicorn-pf -- --nocapture`.
The Python side is the unmodified `particle_filter.py` and `raycaster.py` on the real C++ range_libc
(not the fallback path), with only `rclpy` and messages stubbed. Numbers are the test's printed output.

**Raycaster against range_libc.** Random queries on map `f`: free cells, inside walls, off the map, and
headings from -2 pi to 4 pi.

| Comparison | Rays | Rays differing | Max difference |
|---|---:|---:|---:|
| `calc_range_many`, `calc_range_repeat_angles` (fixture) | 260,000 | 0 | 0 m |
| Same, `--big` set | 6,500,000 | 0 | 0 m (bit-identical `f32`) |
| `scan`, `scan_with_dynamics` (5 poses x 4 beam counts x 7 option sets) | 140 scans | NaN pattern identical | 4.4e-16 m |
| Filter's table trig mode (`TrigMode::Table`, the default) | 1,500,000 | 35 (2.3e-5) | 3.74 m |

The last row is a different numerical method and is not bit-identical: beam directions come from the
angle addition formula. A ray that grazes a corner can miss it, so a rare difference is large. 2 of
the 35 exceed one cell. `TrigMode::Exact` gives the bit-identical path. `scan` and overlay always use
the exact path.

**Filter pieces**, on `pf.yaml` values unless noted:

| Piece | Inputs | Tolerance met |
|---|---|---|
| Sensor table | 2 parameter sets (201x201, 101x101) | relative 5.4e-16 |
| Sensor model, variants 0-4 | 60 particles including off-map, observations with NaN, inf, negative, above max; 1 and 4 threads | relative 4.0e-16 |
| Motion model | 3 actions, dispersion 0 | 1e-14 |
| Expected pose, covariance, base_link conversion, `map_to_world`, `world_to_map` | small sets | 1e-11 or better |
| Global initialization | same random stream, 200 particles | 1e-12 |

For variant 0 the fixture has to supply `np.product`, which NumPy 2 removed (section 5).

**Whole filter replay.** The same LCG stream (`ReplayRng`, `ReplayRandom` in the stubs) replaces
`np.random`, so every resampling decision can be compared. Scripted drive along the raceline, 2160
beams with noise, NaN on miss. Exact trig mode. `np.random.choice` being plain inverse-CDF is asserted
by the fixture generator.

| Run | Updates | Particles | Max pose difference | Max covariance difference |
|---|---:|---:|---:|---:|
| unicorn, variant 2 | 120 | 300 | 1.5e-14 | 6.9e-17 |
| unicorn, variant 3 | 40 | 200 | 6.2e-15 | 2.0e-17 |
| unicorn, variant 1 | 40 | 200 | 4.4e-15 | 2.1e-17 |
| creating_autonomous_car odometry path, `rm` | 120 | 300 | 2.5e-14 | 8.0e-17 |

**Determinism.** `seeded_runs_are_identical_for_any_thread_count` checks that a seed gives identical
particles and outputs across repeats and between 1 and 8 threads. All random draws happen on the
calling thread; threads only cast rays and weigh particles.

**Localization accuracy.** `baseline/run_pf_accuracy.sh`, `baseline/analyze_pf_eval.py`,
`results/pf_eval_accuracy.json`.

- Trajectory: the Rust L1 controller on `unicorn_sim` on map `f`, on the true pose, for 60 s (3.2 laps,
  up to 8.1 m/s, no collisions), 2400 updates. Sim 80 Hz, scan 40 Hz, as the bridge defaults.
- Scans: 2160 beams, 4.7 rad, 10 m, NaN on miss, 0.01 m white noise, laser at +0.27 m. These are the
  bridge's defaults, made by the Rust raycaster, which section 3 shows is bit-identical to range_libc.
  The filter uses 120 rays (`angle_step: 18`).
- Odometry (my choice, not from the stack): speed gets a per-run scale error (std 1%) plus 0.05 m/s
  white noise; yaw rate gets a per-run bias (std 0.01 rad/s) plus 0.05 rad/s white noise.
- One dataset per seed, 10 seeds, the same file read by both filters. Filter seeds differ between
  implementations by necessity (NumPy against ChaCha8). 2000 particles, start from `/initialpose` at the
  true pose. The first 2 s are excluded. Errors are against the true base_link pose.

| Run | Seeds | Pos RMSE median [min, max] (m) | Pos p95 median (m) | Worst pos error (m) | Yaw RMSE median [min, max] (rad) | Worst yaw (rad) | Frames > 0.5 m |
|---|---:|---|---:|---:|---|---:|---:|
| Original Python + range_libc | 10 | 0.0429 [0.0403, 0.0491] | 0.0963 | 0.318 | 0.0072 [0.0066, 0.0076] | 0.057 | 0 |
| Rust, table trig (default) | 10 | 0.0433 [0.0406, 0.0505] | 0.0978 | 0.291 | 0.0073 [0.0067, 0.0077] | 0.059 | 0 |
| Rust, exact trig | 10 | 0.0429 [0.0387, 0.0480] | 0.0944 | 0.264 | 0.0070 [0.0068, 0.0078] | 0.057 | 0 |

Paired over the 10 datasets, Rust table minus original: position RMSE +1.03 mm (std 2.99 mm, Wilcoxon
p = 0.38), yaw RMSE +0.00004 rad (p = 0.56). Rust exact minus original: -0.14 mm (std 3.02 mm, p = 1.0).
I see no accuracy difference between the implementations at this sample size; 10 seeds cannot rule out
one much smaller than the 3 mm spread.

**Closed loop**, controller on the filter's pose instead of the truth: `pf_eval closed` (Rust L1,
`unicorn_sim`) and `baseline/eval_pf_closed_loop.py` (original `Controller.py`, `f110_gym`, original
filter), same noise model, 60 s, 10 seeds each. There is no EKF between filter and controller, unlike
the real stack (`ekf_pf.yaml`), and no compute latency. Noise streams differ between the sides here,
since each has its own trajectory.

| | Collisions | Laps | Pos RMSE median (m) | Worst pos error (m) | Mean \|d\| median (m) | Worst \|d\| (m) |
|---|---:|---:|---:|---:|---:|---:|
| Original | 0 of 10 | 3.23 | 0.042 | 0.303 | 0.042 | 0.130 |
| Rust | 0 of 10 | 3.23 | 0.044 | 0.326 | 0.042 | 0.123 |

**Global initialization** on the same datasets, 3 filter seeds each, 30 runs per side. "Converged" means
the position error stays below 0.3 m from some time until the end of the 60 s run.

| | Converged | Median time (converged runs) | Slowest |
|---|---:|---:|---:|
| Original | 19 of 30 | 0.07 s | 34.2 s |
| Rust | 21 of 30 | 0.12 s | 24.6 s |

Neither is reliable at 2000 particles on this map, in the same way. The filter is not expected to
resolve global localization here, so use `/initialpose`. No run in Rust hit the degenerate-weights
path.

**Unverified:** real lidar or hardware, a real ROS 2 graph, the EKF path, other maps, the
creating_autonomous_car configuration on `pcddt`, and accuracy on `rangelib_variant` values other than
2 beyond the replays above.

## 4. Measured improvements

AMD Ryzen 9 7950X, physical cores 8-15, `taskset`. The machine was shared with other builds during these
runs (load average about 20-30 in these runs), so spikes occur; compare the low runs.

Commands: `baseline/run_pf_timing.sh DATA.bin DIR 400` then `baseline/analyze_pf_timing.py DIR`, on the
dataset of seed 1 (`pf_eval gen --seed 1 --duration 60`). Time per scan is the whole callback: Python
`pf.lidarCB(msg)` with `msg.ranges` as `array.array('f')`, Rust `lidar_cb`. Both include covariance.
Viz has no subscribers in either. Raw data: `results/pf_eval_timing.json`.

**Update time at the original's particle count, `max_particles` 2000, 120 rays** (ms; the first second
excluded; three runs each):

| Implementation | Mean, per run | p50, per run | p99, per run |
|---|---|---|---|
| Original Python + range_libc | 11.52, 12.04, 11.43 | 11.35, 11.85, 11.29 | 14.22, 14.79, 14.18 |
| Rust, 1 thread, table trig | 12.97, 12.27, 11.80 | 12.96, 12.03, 11.56 | 16.60, 15.62, 15.09 |
| Rust, 1 thread, exact trig | 14.66, 14.46, 14.53 | 14.51, 14.24, 14.33 | 18.06, 17.76, 17.92 |
| Rust, 2 threads, table trig | 6.00, 11.62, 6.00 | 5.91, 12.79, 5.88 | 7.70, 21.15, 7.68 |
| Rust, 4 threads, table trig | 11.95, 3.09, 3.10 | 13.19, 3.04, 3.05 | 25.43, 3.93, 3.91 |
| Rust, 8 threads, table trig | 7.01, 1.65, 1.64 | 2.59, 1.61, 1.62 | 23.57, 2.09, 2.06 |

Three multi-thread runs (the 11.62, 11.95 and 7.01 ms ones) stand out. I attribute them to other jobs
occupying those cores at that moment, because rerunning gave the low figures, but I did not confirm it.
They do show that the multi-threaded filter is more exposed to a busy machine: a rayon update waits for
its slowest worker.

**Particles within the 25 ms budget** (the bridge's 40 Hz scan period). Largest measured `max_particles`
whose p99 stays within budget, best of three runs, 400 updates, same dataset. Ladder steps are as in the
table, so the true limit lies between the two listed values.

| Implementation | Fits (p99 ms) | Next step (p99 ms) | Cost (ms per 1000 particles, mean) |
|---|---:|---:|---:|
| Original Python + range_libc | 3000 (20.9) | 3500 (25.7) | 5.7 |
| Rust, 1 thread, exact trig | 2500 (22.2) | 3000 (27.3) | 7.2 |
| Rust, 1 thread, table trig | 3000 (23.2) | 3500 (26.6) | 5.9 |
| Rust, 2 threads | 6000 (22.7) | 7000 (26.9) | 3.0 |
| Rust, 4 threads | 12000 (23.5) | 14000 (27.1) | 1.5 |
| Rust, 8 threads | 24000 (24.5) | 28000 (28.4) | 0.81 |

Single-threaded, the Rust filter is about 3% to 4% **slower** than the original on mean update time
(11.8 against 11.4 ms, best runs) and has the same capacity. With 8 threads it runs 2000 particles in
1.6 ms (7.2 times the single-threaded Rust figure) and fits 8 times as many particles in the budget.
A 40 Hz budget assumes the core is otherwise free; on the car other nodes need CPU too, so the original's
budget is less comfortable than the table suggests.

**The extra particles do improve accuracy.** Same 10 datasets and filter seeds (Rust, default mode, run
off-line without a time limit, so only the 8-thread timing above says they fit):

| `max_particles` | Pos RMSE median [min, max] (m) | Worst pos error (m) | Yaw RMSE median (rad) | Thread count that fits 25 ms |
|---:|---|---:|---:|---:|
| 2000 | 0.0433 [0.0406, 0.0505] | 0.291 | 0.0073 | 1 |
| 8000 | 0.0346 [0.0319, 0.0374] | 0.218 | 0.0068 | 4 |
| 24000 | 0.0320 [0.0314, 0.0358] | 0.164 | 0.0067 | 8 |

The original was not run at these counts, because it does not fit the budget above 3000. The improvement
flattens: going from 2000 to 8000 removes about 9 mm of RMSE, and tripling again about 3 mm.

Ray kernel only, `taskset -c`, best of 30, two runs on different cores, on 60,000 rays from the fixture:
`target/unicorn-pf/release/examples/ray_bench baseline/fixtures/pf_rays.bin 30` and
`baseline/bench_range_libc.py baseline/fixtures/pf_rays.bin 30`.

| Kernel | ns/ray |
|---|---:|
| range_libc C++ | 53.3, 55.6 |
| Rust table trig (default) | 55.1, 58.2 |
| Rust exact trig | 64.0, 67.6 |

Exact mode is slower than the C++ because of two separate libm calls per ray, where I believe GCC merges
them into one `sincosf`; I did not disassemble it to confirm. A trial with `unsafe` unchecked conversion
and indexing gave 47.3 ns/ray (table) and 55.0 ns/ray (exact), about 14% faster. I did not keep it: the
gain is small against what threads give, and the crate has no `unsafe`.

## 5. Bugs found in the original

| File:line | Problem | Failing input | Status |
|---|---|---|---|
| `RangeLib.h:548,606` with `gym_bridge.py` `raycaster_nan_on_miss` (default true) | `(int)r` on NaN is undefined. The result depends on compiler flags. With `setup.py`'s `-ffast-math`, measured: NaN becomes r = 0, so a no-return beam scores as "measured 0 m" rather than as max range. Built without `-ffast-math` (`-O3` only), `eval_sensor_model` **segfaults** (exit 139). 2.3% of the filter's rays were NaN on map `f` in the dataset above | `eval_sensor_model([NaN], ...)` | Preserved as the `-ffast-math` result (`f32::max` gives the same index). Rust cannot crash. The scoring choice is for you to decide |
| `particle_filter.py:329-330` | The 3x3 covariance is written over the first nine entries of the 6x6 `pose.covariance`, so yy lands at index 4 instead of 7 and the yaw variance at 8 instead of 35 | any update | Preserved. `PfOdom.covariance` holds the nine values |
| `particle_filter.py:688`, then `:672` | If every weight underflows to 0, normalizing gives NaN and the next `np.random.choice` raises `ValueError`, killing the node. Reproduced: 100 particles inside a wall block, 120 rays, observation 5 m: sum of weights 0, `ValueError: probabilities contain NaN` | as stated | Fixed: Rust restarts from uniform weights and counts it in `degenerate_updates()`. Valid inputs are unaffected |
| `particle_filter.py:653` | `np.product` no longer exists in NumPy 2, so `rangelib_variant: 0` raises `AttributeError` | variant 0 on NumPy 2 | Fixed by the port (no such call). Same results as `np.prod` |
| `particle_filter.py:648` | `astype(np.uint16)` on an observation that rounds below zero wraps, then raises `IndexError`. Scan noise can produce this near walls | variant 0, range -0.1 m | Fixed: clamped to 0 |
| `particle_filter.py:702` | Arithmetic mean of unwrapped headings. After global initialization (headings in 0 to 2 pi) hypotheses near 0 and near 2 pi average to about pi, until particles converge | global init | Preserved |
| `stack_master/config/pf.yaml:7` | Typo `publis_tf`, so `publish_tf` is `None` (falsy). Harmless, but the setting has no effect | | Preserved: the yaml key is ignored, default false |
| `range_libc_pybind.cpp:64` vs `:90` | The array constructor stores `origin_theta`, the message constructor `-yaw`: opposite signs for a rotated map. All maps here have yaw 0 | rotated map | Preserved |
| `range_libc_pybind.cpp:84` | Only `data > 10` is occupied, so unknown cells (-1) are transparent to rays while being non-permissible for particles. Map `f` has no unknown cells | map with unknown cells | Preserved |
| `particle_filter.py:416` | The base_link twist is integrated as if it were the laser's motion, ignoring `0.27 * wz` lateral velocity of the laser. This may contribute to the 4 cm error floor; not measured | turning | Preserved |
| creating_autonomous_car `particle_filter.py:371` | `orientation - last_pose[2]` is not wrapped, so it jumps by 2 pi at the +-pi crossing. All particles jump together, so sin/cos and the spread are unaffected; only the reported yaw does | crossing +-pi | Preserved |
| `raycaster.py:scan` | `max_range` above the engine's maximum clamps at the engine's range, and the miss test then fails, drawing a false wall | engine 10 m, `max_range=30` | Preserved. The fixtures only cover `max_range` below the engine's |

## 6. Follow-ups for the ROS 2 node layer

Node `particle_filter`. Construct `ParticleFilter::new(params, OdomModel::Velocity, &grid, ChaChaPfRng::seed(s), threads)`.

**Parameters** (`stack_master/config/pf.yaml` plus `config/SIM|CAR/vehicle_config.yaml`): `PfParams` has
them under the same names. New here: `threads` (1 is the original's behaviour), a seed, `TrigMode`.
`scan_topic: scan`, `odometry_topic: vesc/odom`. The launch file remaps `/clicked_point` to
`/pf_global_initialize` and loads `pf.yaml` then the vehicle config.

**Startup:** call `/map_server/map` (`nav_msgs/GetMap`), waiting for the service, and convert to `OccupancyGrid`.

| Direction | Topic | Type | QoS | Method |
|---|---|---|---|---|
| Sub | `scan_topic` | `LaserScan` | `qos_profile_sensor_data` (CAC: depth 1) | `lidar_cb`; stamp is `sec + nanosec * 1e-9` |
| Sub | `odometry_topic` | `Odometry` | depth 1 | `odom_cb(pose, vx, wz)` |
| Sub | `/initialpose` | `PoseWithCovarianceStamped` | depth 1 | `initialize_pose` |
| Sub | `/clicked_point` | `PointStamped` | depth 1 | `initialize_global` |
| Pub | `/pf/pose/odom` | `Odometry` | depth 1 | `PfUpdate.odom`: frame `map`, child `base_link`, `twist.linear.x = speed`, stamp now |
| Pub | `/pf/viz/inferred_pose` | `PoseStamped` | depth 1 | `inferred_pose`; frame `/map`; if `viz` and subscribed |
| Pub | `/pf/viz/particles` | `PoseArray` | depth 1 | `viz_particles()`; if `viz` and subscribed |
| Pub | `/pf/viz/fake_scan` | `LaserScan` | depth 1 | `fake_scan()`; frame `/laser`, `range_min` 0, `range_max` the scan's max |
| Pub | `/pf/viz/poly1` | `PolygonStamped` | depth 1 | Created but never published |
| TF | `map -> laser` | | | Only if `PfUpdate.publish_tf`, stamped with the scan's stamp |

**TF lookup:** `base_link -> laser`, latest, retried until found, once: `set_base_to_laser(x, y, yaw)`.
Until then `/pf/pose/odom` carries the laser pose, and the original warns once. Not used in `creating_autonomous_car`.

**Timers:** none; updates run in the callback. Budget at the bridge's 40 Hz scan is 25 ms. For
creating_autonomous_car use `OdomModel::PoseDelta`: `odom_cb` updates and returns the output, `lidar_cb` returns `None`.

**Threading:** `lidar_cb` needs `&mut self`, so wrap it or run a single-threaded executor. `threads > 1`
uses its own rayon pool.

## 7. ROS 2 nodes

| Executable | Source | Topics, QoS | Parameters |
|---|---|---|---|
| `particle_filter` | `ros/src/bin/particle_filter.rs` | As in section 6, plus `/tf` and `/tf_static` subscriptions (depth 100; static is transient-local) for the `base_link -> laser` lookup. Service client `/map_server/map` | `pf.yaml` plus `vehicle_config.yaml`, same names. New and optional: `threads` (default 1), `seed` (default from the clock), `trig_mode` (`table`, `exact`), `odom_model` (`velocity`, `pose_delta`) |

**Smoke test** (docker, `ROS_DOMAIN_ID=17`), started with `--params-file pf.yaml --params-file SIM/vehicle_config.yaml` against the Rust `gym_bridge`, with a throwaway `GetMap` server, since `nav2_map_server` is not in the image:

- Waited for the map service, built the filter, and read `base_link -> laser` as (0.270, 0, 0) from `/tf_static`.
- 40 Hz `/pf/pose/odom`. After `/initialpose`, driving 2 m/s straight on the `f` straight for 3 s: position error against `/car_state/odom` median 1.4 cm, p95 4.5 cm, max 6.4 cm, over 121 updates. This compares with the latest odometry message, on a short straight, so it is a wiring check and not an accuracy figure; section 3 has those.
- `/pf/viz/particles` (60 poses), `/pf/viz/fake_scan` (120 rays, frame `/laser`), `/pf/viz/inferred_pose`, TF `map -> laser` with `publish_tf:=true`.
- `odom_model:=pose_delta threads:=4`: 80 Hz updates from odometry, with the error about 0.24 m as expected since that mode reports the laser pose, 0.27 m ahead of base_link.

**Points for whoever wires it up:**
- In `pose_delta` mode the scan subscription is reliable, depth 1, as in `creating_autonomous_car`. It does **not** match the best-effort `/scan` from `scan_overlay`; I saw it get no scans that way. It matches the bridge's own reliable `/scan`.
- With `publish_tf:=true` and no `base_link -> laser` static transform on the graph, the lookup resolves through `map` and caches a wrong offset: measured (6.006, -0.004, -3.161). The original's lookup has the same dependency on the transform tree. The stack's default is `publish_tf` false.

**Not exercised:** `nav2_map_server` itself, the real launch files, a real lidar, `/clicked_point` global re-initialization through the node, and running with `viz: 0`. Clippy is not available in the docker image, so the node has not been through it.

No marker topic is used as data by this node.

## 8. Fixes

All flags default to `false`, and with them off the filter behaves as before: the parity tests pass unedited, and a run with flags off reproduced the earlier run's estimates exactly (2400 poses, dataset 1). Tests are in `crates/unicorn-pf/tests/fixes.rs`.

**How to set them:** fields of `unicorn_pf::PfParams`, read by serde from the `particle_filter` yaml section, and ROS parameters of the same name on the `particle_filter` node: `fix_pf_nan_as_max`, `fix_pf_covariance`, `fix_pf_circular_mean`, `fix_pf_laser_velocity`.

| Flag | Defect | What changed | Test | Measured before and after | Known risk |
|---|---|---|---|---|---|
| `fix_pf_nan_as_max` | `RangeLib.h:548,606` with `gym_bridge.py` NaN on miss | A NaN beam indexes the sensor table's max-range row instead of the 0 m row | `nan_scores_as_max_range_only_with_the_flag`: exact table entries, off and on | Pos RMSE -6.37 mm (0.0446 to 0.0377 m), 27 of 30 runs better, p = 4e-7. Yaw RMSE -1.35 mrad | Measured only on clean simulated misses (beams past 10 m). A real lidar also returns nothing from dark or glancing surfaces close by, and those now count as evidence of open space. No dropout test was run. Closed loop: worst \|d\| 0.123 to 0.140 m, see below |
| `fix_pf_covariance` | `particle_filter.py:329-330` | x, y, yaw terms go to rows and columns 0, 1, 5 of the 6x6 | `covariance_goes_to_its_6x6_slots_only_with_the_flag` | Pose unchanged, as designed: paired difference exactly 0. Smoke test: yy 0.0158 at index 7, yaw at 35 | The EKF reads this topic (`ekf_pf.yaml` `odom1`). It has been getting cov(yaw, y) as its y variance, which can be near 0 or negative, and will now get real variances, so its trust in the filter changes. **Not measured:** there is no EKF in this evaluation |
| `fix_pf_circular_mean` | `particle_filter.py:702` | Heading is `atan2` of weighted sin and cos, in (-pi, pi]. With it, the heading variance is taken about that mean | `circular_mean_handles_the_wrap_only_with_the_flag`: headings around 0 gave about pi off, 0 on; variance about 9 off, below 0.05 on | After convergence no effect: pos RMSE change 0.00 mm, yaw 0.00 mrad. Global init, mean yaw error in the first second: 1.331 to 1.319 rad, no real change | The reported yaw is now wrapped rather than continuous; anyone differencing it must unwrap. Small extra cost: one `sin_cos` per particle per update, not timed |
| `fix_pf_laser_velocity` | `particle_filter.py:416` | Motion uses the laser's velocity, `v + w x r`, from the `base_link -> laser` transform. No transform, no change | `laser_velocity_tracks_a_turning_laser_only_with_the_flag`: 2.5 s dead reckoning at 2 m/s, 2 rad/s, worst error 0.590 m off, 0.052 m on | Pos RMSE -2.17 mm (0.0446 to 0.0428 m), 20 of 30 better, p = 0.026. Mean lateral error toward the turn -12.6 to -2.0 mm | Depends on the transform being right; in sim the URDF says 0.275 m while the scan comes from 0.27 m. The evaluation's transform is the true 0.27 m. `OdomModel::PoseDelta` does not use it |

**Accuracy per flag.** `baseline/run_pf_fix_eval.sh DIR`, then `baseline/analyze_pf_fix_eval.py DIR`; `results/pf_fix_eval.json`. The datasets of section 3, 10 datasets x 3 filter seeds, same seeds on every setting, 2000 particles, table trig, the first 2 s excluded. Accuracy does not depend on machine load. The 30-run baseline median (0.0446 m) is a little above section 3's 10-run median (0.0433 m) because of the extra seeds.

| Setting | Pos RMSE median [min, max] (m) | Pos p95 median (m) | Worst pos (m) | Yaw RMSE median (rad) | Paired pos RMSE change, mean +- std (mm) | Wilcoxon p | Runs better | Lateral error toward the turn (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| all off | 0.0446 [0.0389, 0.0593] | 0.0989 | 0.494 | 0.0071 | | | | -12.6 |
| `fix_pf_nan_as_max` | 0.0377 [0.0325, 0.0498] | 0.0804 | 0.403 | 0.0057 | -6.37 +- 5.21 | 4e-7 | 27/30 | -15.9 |
| `fix_pf_covariance` | 0.0446 [0.0389, 0.0593] | 0.0989 | 0.494 | 0.0071 | 0.00 | | 0/30 | -12.6 |
| `fix_pf_circular_mean` | 0.0446 [0.0389, 0.0593] | 0.0989 | 0.494 | 0.0071 | 0.00 (below 0.005) | | | -12.6 |
| `fix_pf_laser_velocity` | 0.0428 [0.0395, 0.0520] | 0.0982 | 0.347 | 0.0072 | -2.17 +- 4.88 | 0.026 | 20/30 | -2.0 |
| all on | 0.0384 [0.0336, 0.0462] | 0.0824 | 0.386 | 0.0058 | -6.41 +- 5.67 | 3e-7 | 29/30 | -5.4 |

No flag made open-loop pose accuracy worse. All on is no better than `fix_pf_nan_as_max` alone in RMSE, though its worst run (0.0462 m) is better and its lateral bias is smaller. Comparing the "all on" and nan rows, the velocity fix's gain is not additive.

**The 4 cm floor.** My suspicion in section 5 was only partly right. The laser velocity fix does remove a turn-correlated lateral bias of about 1 cm, but that is about 5% of the RMSE. Most of the floor remains with every flag on (3.8 cm).

**Closed loop**, controller on the filter's pose, 10 seeds, 60 s, no EKF:

| Setting | Collisions | Laps | Pos RMSE median (m) | Worst pos (m) | Mean \|d\| median (m) | Worst \|d\| (m) |
|---|---:|---:|---:|---:|---:|---:|
| all off | 0 | 3.23 | 0.0436 | 0.326 | 0.0421 | 0.123 |
| `fix_pf_nan_as_max` | 0 | 3.23 | 0.0403 | 0.230 | 0.0436 | 0.140 |
| `fix_pf_covariance` | 0 | 3.23 | 0.0436 | 0.326 | 0.0421 | 0.123 |
| `fix_pf_circular_mean` | 0 | 3.23 | 0.0440 | 0.367 | 0.0425 | 0.123 |
| `fix_pf_laser_velocity` | 0 | 3.23 | 0.0425 | 0.359 | 0.0392 | 0.130 |
| all on | 0 | 3.23 | 0.0380 | 0.288 | 0.0414 | 0.137 |

Racing behaviour is not shown to improve. `fix_pf_circular_mean` barely changes the pose, yet moved these numbers by 0.4 mm and worst position by 41 mm, which gives a rough idea of the noise at this sample size. Against that, the worse worst-case \|d\| of `fix_pf_nan_as_max` (+17 mm) and the all-on setting (+14 mm) may or may not be real. Tracking error did not improve with the better pose, and I have no explanation I have tested.

**Global initialization**, 10 runs each, same seeds: converged off 6/10, nan 8/10, laser velocity 7/10, all on 7/10. Median convergence time was 6.3 s for each single flag but **33.9 s with all on**, over only 7 converged runs. Too few runs to conclude anything; it should be rechecked before relying on global initialization with all flags on.

**Decided not to fix:** the remaining section 5 entries (`publis_tf` typo, the rotated-map sign, transparent unknown cells, CAC's unwrapped delta, `max_range` above the engine's). They were not requested, and none has a shown effect here. `pcddt` stays out of scope as instructed.

