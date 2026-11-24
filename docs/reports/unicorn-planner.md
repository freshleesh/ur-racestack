# unicorn-planner

## 1. Ported

| Original | Lines | Rust module | launched by `race.launch.xml`? |
|---|---:|---|---|
| `planner/spliner/spliner/spliner_node.py` | 674 | `spliner.rs` (`ObstacleSpliner`) | No (only a header comment mentions it) |
| `planner/spliner/spliner/static_avoidance_node.py` | 721 | `static_avoidance.rs` (`StaticAvoidance`) | Yes |
| `planner/spliner/spliner/start_spline_node.py` | 440 | `start_spline.rs` (`StartSplineV1`) | No |
| `planner/spliner/spliner/start_spline_node_v2.py` | 468 | `start_spline.rs` (`StartSplineV2`) | Yes |
| `planner/recovery_spliner/recovery_spliner/recovery_spliner_node.py` | 727 | `recovery.rs` (`RecoverySpliner`) | Yes |
| `planner/spliner_planner/spliner_planner/dynamic_avoidance_node.py` | 616 | `dynamic_avoidance.rs` (`DynamicAvoidance`) | No (`ot_planner` selects `lane_change` or `sqp`) |
| `planner/spliner_planner/spliner_planner/update_waypoints.py` | 172 | `update_waypoints.rs` (`UpdateWaypoints`) | Yes, through the `lane_change_planner` or `sqp_planner` copy |
| `creating_autonomous_car/planner/planner/local_planning.py` | 807 | `local_planning.rs` (`LocalPlanning`) | No (not in this launch file) |

**`update_waypoints.py` copies:** the three copies (`spliner_planner`, `lane_change_planner`, `sqp_planner`) are byte-identical (same MD5, `22bbc24a…`), so one port covers all of them.

**`local_planning.py` is a partial student skeleton.** `cluster`, `l_shape_fitting`, `tracking` and `trailing` contain `### Write your code ###`. As written, perception never produces an obstacle and `trailing` returns 4.0. The Frenet spline, the builders and spline avoidance are complete and are ported. See section 2.

Supporting code that had to be ported or written, all in this crate. None of it replaces anything in `unicorn-core`. These could move to shared code later:

| Original | Rust | Note |
|---|---|---|
| `scipy BPoly.from_derivatives` | `interp::BPolyCubic` | Used by static, start, recovery, dynamic |
| `scipy InterpolatedUnivariateSpline` | `interp::InterpolatedUnivariateSpline` | Called only by `spliner_node` (other files import it unused). Wraps core's not-a-knot spline, because FITPACK's `k=3` interpolating knots are not-a-knot |
| `scipy CubicSpline(bc_type='natural' / 'periodic')`, `PchipInterpolator` | `interp::PiecewiseCubic` | `local_planning` only |
| `scipy.signal.savgol_filter(x, 51, 2)` | `savgol::savgol_filter_quadratic` | Static only. Closed-form hat matrix instead of `lstsq` |
| `tph.calc_head_curv_num` (open path) | `tph.rs` | |
| CCMA, ForzaETH fork | `ccma.rs` | Pascal kernel, padding mode, 2D only |
| `grid_filter.py` | `grid_filter.rs` | Separable running-count erosion instead of `cv2.erode` |
| `transforms3d quat2euler`, NumPy and Python helpers | `common.rs`, `np.rs` | |

Akima is not used by any of these files. `scipy.optimize.minimize` and `argrelextrema` are imported but never called.

## 2. Not ported

- **New perception for `local_planning`: not implemented.** `SkeletonPerception` reproduces the empty TODOs, and a real one plugs in through the `Perception` trait. On real scans the node therefore never sees an obstacle, exactly like the Python as shipped. Spline avoidance was tested by injecting `track`. I added no new implementations, so everything in `local_planning.rs` is ported rather than new.
- Debug markers: every `*/markers`, `considered_OBS`, `propagated_obs`, `spline_samples`, `lookahead_point`, `checkpoints`, `/spline_sample_points`, `/updated_waypoints_marker`, `/local_waypoints/markers`, `/local_planning/candidates`. There were no matplotlib plots in these files.
- Latency topics and the `measure` and `from_bag` parameters. `from_bag` only changes a marker colour.
- Code the nodes can never reach: the `adaptive`, `adaptive_velheuristic` and `heuristic` modes of `_predict_obs_movement` (no caller passes `mode`), and in the static node `_obs_filtering`, `_predict_obs_movement` and `_check_ot_side_possible` (never called).
- Parameters declared but never read: `save_params`, `n_loc_wpnts`, and `pre_apex_*`/`post_apex_*` in the static node.
- ROS parameter range validation (descriptors). See section 6.

## 3. Verification

**Method.** `baseline/gen_planner_fixtures.py` runs the original node classes, `FrenetConverter`, `GridFilter`, tph, CCMA and SciPy with `rclpy` and the message packages stubbed. It records event logs on real data: `maps/f/global_waypoints.json` (IQP line), `f.png`/`f.yaml` as the occupancy grid, and `ot_sectors.yaml`. `tests/golden_planner.rs` replays the logs. Where Python raised, Rust must return `Err`. Versions: SciPy 1.18.1 and NumPy 2.2.6 (SciPy resolves from `~/.local`, not from `baseline/.env`).

Run: `CARGO_TARGET_DIR=target/unicorn-planner cargo test --release -p unicorn-planner -- --nocapture --test-threads=1`. Result: 18 unit tests and 11 golden tests pass. Clippy reports nothing in this crate (`unicorn-core` has 3 warnings of its own, left alone). `rustfmt` and `clippy` were missing from the toolchain, so I added them with `rustup component add rustfmt clippy`.

**Avoidance paths against the original.** Tolerance: 1e-9 on x, y, s, d, vx and psi, 1e-6 on kappa. `id`, side strings and flags must match exactly.

| Node | Steps: path / empty / raises | Points compared | Max error x, y | Max error psi | Max error kappa |
|---|---|---:|---|---|---|
| spliner | 142 / 132 / 1 | 24,426 | 5.2e-14 | not set | not set |
| static | 86 / 24 / 1 | 15,433 | 2.3e-12 | 1.4e-11 | 6.8e-11 |
| start v1+v2 | 9 / 4 / 1 | 861 | 5.3e-15 | 2.0e-14 | 1.9e-13 |
| recovery (plain path) | 75 / 3 / 0 | 8,869 with blended | 1.1e-14 | 6.1e-14 | 5.2e-13 |
| recovery (blended path) | 4 / 74 / 0 | included above | | | |
| dynamic | 42 / 92 / 2 | 4,913 | 2.0e-13 | 4.3e-13 | 1.7e-12 |
| local_planning | 88 avoid, 16 free, 12 trailing | 2,436 | 4.3e-14 | 5.1e-14 | 2.4e-12 |
| update_waypoints | 15 events | 11,670 speeds | vx 8.9e-16 | | |

Scenarios covered:

- Static and moving obstacles on both sides and in the centre, plus seeded random obstacles over the lap.
- Finish-line wrap, using a scan of 72 obstacle/gap/speed combinations around s=0. Paths that actually cross s=0: spliner 73, static 43, local 34, dynamic 5.
- Infeasible cases: track-bound abort, oversized obstacle, large erosion kernel, no map, refused side switch, car off the map, both candidates infeasible.
- Stateful cases: moving obstacles over several ticks, the OT hold going stale, and the commit-and-release in `local_planning`.
- `ot_sectors.yaml`: both sectors on map `f` ship with `ot_flag: false`, so the state machine's `/ot_section_check` stays false and the dynamic node never plans with the shipped file. Those two cases return nothing on both sides. All other dynamic cases force the flag true. With the flag forced true, sector 1's mid-sector case gives a 132-point path and sector 0's gives none.

**Interpolators against SciPy** (21,446 evaluations over knots, midpoints, random interior points, and extrapolation at ±1e-9, ±0.5 span and ±3 spans). Far extrapolation is scored relative to `1 + |v|`, because the absolute values get large.

| Function | Interior / periodic max error | Extrapolation, relative |
|---|---|---|
| BPoly | 5.8e-15 | 3.0e-15 |
| InterpolatedUnivariateSpline | 1.8e-14 | 4.8e-15 |
| Natural cubic (values, d1, d2) | 1.2e-13 | 2.4e-14 |
| Periodic cubic (values, d1, d2) | 1.9e-12 | wraps periodically, in the first column |
| PCHIP (values, d1, d2; `extrapolate` on and off) | 1.1e-13 | 1.3e-13; NaN outside matches when off |
| savgol | 3.4e-13 | n/a |
| CCMA | 3.6e-15 | n/a |
| tph | psi 2.7e-15, kappa 1.8e-14 | n/a |

Grid filter: the eroded image is identical to `cv2.erode` (FNV-1a over all cells) for kernels 1, 2, 3, 4, 5, 8 and 20, plus 1,400 point queries. `np.arange` agrees within 1.1e-16 relative, but **not bit for bit**: this NumPy build rounds differently by an ulp at some indices.

**Checking that the tests can fail.** I applied 23 deliberate source mutations. The first run caught 14 of 21, 1 did not compile, and 6 survived, which exposed real gaps: no rounding ties, too little `smooth_len` coverage, no direct check of candidate costs. I added fixtures for those and retargeted the bad mutants (2 only touched a comment or the wrong line, and 1 was equivalent on this map because `d_m` is all zero). With those changes 22 of the 23 are caught, and the remaining one is the equivalent mutant, which a stronger mutant replaced. The first-run catches were not rerun after the later test additions and small clippy refactors, but the full test suite was.

**Unverified, stated plainly:**

- Nothing ran under real ROS. The originals ran against stub messages, so type checks that real `rclpy` messages perform were not exercised.
- `/map` is built with my reading of nav2 `map_server`'s trinary conversion (row flip included). If the stack's `/map` comes from `gym_bridge` or differs, the bounds checks could differ. The conversion is applied identically on both sides, so parity holds, but the conversion itself is unconfirmed.
- CCMA is vendored at ForzaETH commit `6b8a80e`. The install scripts do not pin a commit, so the car may run another version. `baseline/.env` lacks `ccma`, so regeneration uses `baseline/vendor/ccma/`.
- Only map `f` was tested. No closed-loop run with these planners was done, and the crate has not been integrated with `unicorn-stack`.
- NaN ordering in Python's `sorted` and `min` is not replicated exactly. NaN inputs were checked only for "no panic" and, in a few cases, for `Err` where Python raises.
- Near-equal values can flip a branch. `_avoid_d_at` wraps a full lap for a sample a rounding step below `ego_s`, and it jumps at `s_d` when a wall clamp leaves the end non-zero. Rust's `ego_s` differs from Python's by up to 2.8e-14. No output flip was observed in 112 cases and 120 candidate probes, but one is possible in principle.
- `DynamicNoWait` in the generator skips the original's `wait_for_messages`, because that method crashes (bug 1). Everything else in that class is the original.
- Rust `step()` returns `NotReady` when a required message is missing, even in cases where Python would only fail once an obstacle exists.

## 4. Measured improvements

Per-call `step()`/`loop()` time on the same inputs, 100 calls per repeat, 5 repeats per round, 4 alternating rounds (20 medians per side), pinned to one core. Output lengths matched on both sides for every scenario.

```
CARGO_TARGET_DIR=target/unicorn-planner cargo build --release -p unicorn-planner --example planner_timing
taskset -c 26 target/unicorn-planner/release/examples/planner_timing --repeat 5 --out results/planner_timing_rust_N.json
taskset -c 26 baseline/.env/bin/python baseline/gen_planner_fixtures.py --timing --repeat 5 --timing-out results/planner_timing_python_N.json
```

| Scenario (waypoints out) | Rust median µs (range of medians) | Python median µs (range of medians) | Ratio of medians | Most conservative ratio (slowest Rust / fastest Python) |
|---|---|---|---|---|
| spliner (128) | 15.8 (12.4–19.3) | 1,305 (883–4,479) | 82× | 46× |
| static_avoidance (211) | 1,288 (797–1,295) | 5,777 (4,353–12,931) | 4.5× | 3.4× |
| start_v2 (115) | 702 (441–714) | 1,929 (1,829–2,539) | 2.7× | 2.6× |
| recovery (105) | 641 (396–648) | 2,390 (1,984–5,646) | 3.7× | 3.1× |
| recovery_blended (103+111) | 1,305 (812–1,328) | 4,894 (4,176–11,601) | 3.7× | 3.1× |
| dynamic_avoidance (132) | 832 (514–845) | 15,392 (10,736–34,304) | 18× | 13× |
| local_planning (21) | 143 (108–144) | 12,309 (8,642–24,699) | 86× | 60× |

Read these with care:

- **The machine was heavily loaded.** Load average was 53–64 on 32 threads, because other ports were building. Both sides show roughly 1.6× bimodal jumps between rounds. Worst-case tails are not trustworthy: p99 reached 4.3 ms in Rust and 85 ms in Python.
- **Python's numbers are not a full picture of the real node.** Python builds stub markers and messages and publishes to a stub, while Rust builds no markers at all. Real `rclpy` serialization is on neither side. So these ratios compare planning work under those conditions, not end-to-end node latency.
- The smallest gains (2.7× to 4.5×) are on the paths that call `get_frenet` per sample, which scans all 778 waypoints in `unicorn_core`. I did not profile this, so that is a likely cause and not a measured one.
- Not measured: memory use, and allocation counts. The planning calls still allocate per call (result vectors and spline tables). I did not pursue reusable buffers.

Raw data: `results/planner_timing_{rust,python}_{1..4}.json`.

## 5. Bugs found in the original

All are preserved unless the row says otherwise. Paths are under `unicorn-racing-stack/planner/` unless given in full.

| # | Location | Problem and concrete evidence | Status |
|---|---|---|---|
| 1 | `spliner_planner/.../dynamic_avoidance_node.py:287` | `None in waitlist` with NumPy arrays raises `ValueError: The truth value of an array…` as soon as `/global_waypoints_scaled` arrives, so **the node cannot start**. Reproduced with the original class (`original_wait_for_messages_raises` in the fixture). | Not reproduced: Rust returns `NotReady` until ready. Would otherwise make the port useless |
| 2 | same file `:401-402` | `np.abs(self.scaled_wpnts - v).argmin()` on the `(n, 2)` `[s, d]` array flattens it, so the index is about double: `s_start=14.0` gives 280, the true index is 140. The wrong waypoint region feeds side selection and kappa. | Preserved |
| 3 | same file `:493` (with `:435`) | `temp_s` and `s_avoidance` are not wrapped, and `FrenetConverter.get_cartesian` extrapolates position beyond the line's end: 8 m past the line lands 44.9 m from the wrapped point, 12 m past lands 147 m away. Correction: I first said this was consistent with most dynamic wrap steps returning nothing. Section 8 shows that was wrong: in a scan of 96 inputs, wrapping rescues only 12, and `more_space` returning no side is a common cause of the rest. | Preserved |
| 4 | same file `:547` | `(s, d)` are sorted, `(x, y)` are not, so they disagree after a wrap: `wrapscan_0.2_0.2_4.0` has `s_m[0]=0.0` while its `(x, y)` projects to s=73.95. Max mismatch 8.67 m in s, 0.57 m in d. | Preserved |
| 5 | same file `:562` | `id=len(evasion_wpnts)` reads the empty list, so every id is 0. | Preserved |
| 6 | same node, `updated_wpnts_cb` usage | `/global_waypoints_updated` is not waited for, so `TypeError` when absent (`missing_updated_raises`). A zero-length obstacle gives a 1-point `s_avoidance` and `IndexError` in tph (`short_length_zero`). | `Err` instead of a crash |
| 7 | `spliner/spliner/spliner_node.py:514,580` | `_predict_obs_movement` mutates the stored message in place, so an obstacle is re-propagated every 20 Hz tick until a new message arrives. At vs=3: 26.45, 26.90, 27.35, 27.80, 28.25 m over 0.25 s, so 0.45 m per 0.05 s tick, which is 3× its real speed. Correction: this needs a message held across ticks. It has no effect at the stack's configured 40 Hz tracker rate (section 8). | Preserved |
| 8 | same file `:213-214` | The comment says ensure `dist1 >= dist0`, but the code uses `min`. `pre_apex_dist1=6, pre_apex_dist2=7` gives `[-4, -4.5, -4.9, …]`, non-monotonic, so `ValueError: x must be increasing` and the node dies. | `Err` instead of a crash |
| 9 | `spliner/spliner/start_spline_node_v2.py` (BPoly call) | A clicked pose equal to the car's pose raises `ValueError` (`v2_click_equal_car_raises`), which kills the launched start node. | `Err` instead of a crash |
| 10 | `recovery_spliner/.../recovery_spliner_node.py:402` | `smooth = cos(yaw), sin(yaw) * smooth_len` scales only y. No effect at the default `smooth_len=1.0`. | Preserved |
| 11 | same file `:352` | The latency topic publishes `1/(end-start)` (Hz), while other nodes publish seconds. | Topic not ported |
| 12 | `spliner/.../static_avoidance_node.py:507`, `start_spline_node_v2.py:387`, `start_spline_node.py:359` | `v=2` is hard-coded on the path; the computed `vi` only sizes markers. May be intended, so flagged for your decision. | Preserved |
| 13 | `spliner_planner/.../update_waypoints.py:109-110` | `wpnts[0].vx_mps` and `wpnts[-1].vx_mps` are bare expressions, so the duplicate closing waypoint is never synced. | Preserved |
| 14 | `creating_autonomous_car/planner/planner/local_planning.py:342,362` | The closure test uses 1e-6 but SciPy's periodic check allows only about 1e-15. A 1e-9 gap neither gets closed nor passes: `ValueError`. Reproduced. | `Err` instead of a crash |
| 15 | `race_utils/.../grid_filter/grid_filter.py:49` | Unknown cells (-1) count as free. | Preserved |
| 16 | same file `:65` | `int()` truncates toward zero, so a point up to one cell below the origin maps to pixel 0 rather than outside. | Preserved |
| 17 | `stack_master/maps/f/ot_sectors.yaml` | Not a code bug: both sectors have `ot_flag: false`, so no overtaking section exists on this map as shipped. | For your information |

Behaviour changes for you to decide: bugs 2, 3, 4, 7 and 13 look most likely to matter on track. Bugs 2 to 5 only affect the unlaunched dynamic node, and bug 7 only the unlaunched `spliner_node`. Bug 13 is in the launched `update_waypoints`.

## 6. Follow-ups for the ROS 2 node layer

Common points:

- Treat `Err(NotReady)` as "skip this tick". Log other `Err`s without killing the node.
- `yaw` inputs: use `quat2euler_yaw(w, x, y, z)` for the racing-stack nodes, and `quaternion_to_yaw(x, y, z, w)` for `local_planning`.
- `/car_state/odom_frenet` carries `pose.position.x=s`, `.y=d`, `twist.linear.x=vs`.
- Default QoS is depth 10, volatile, unless noted.
- Pass `now` as ROS time in seconds. `update_waypoints` used wall time in the original.
- `/map` QoS for `GridFilter`: depth 1, TRANSIENT_LOCAL, KEEP_LAST. Only the first map is used. The ROS layer must enforce the original descriptor ranges, because Rust's `set_params` does not.
- Build `Obstacle.d_left`/`d_right` as signed Frenet edges (`d_center ± size/2`), and send full param structs on change. Convert `/map` to `OccupancyGrid` in `grid_filter.rs`.

| Node | Rate | Subscribes | Publishes | Parameters (default) |
|---|---|---|---|---|
| `spliner_node` | 20 Hz | `/tracking/obstacles`, `/car_state/odom_frenet`, `/global_waypoints`, `/global_waypoints_scaled` | `/planner/avoidance/otwpnts` | `post_sampling_dist` 5.0, `post_min_dist` 1.5, `post_max_dist` 5.0, `spline_scale` 0.8, `evasion_dist` 0.6, `obs_traj_tresh` 1.0, `spline_bound_mindist` 0.3, `pre_apex_dist0/1/2` 4/3/2, `post_apex_dist0/1/2` 4.5/5/5.5, `kd_obs_pred` 1.0, `fixed_pred_time` 0.15, `kernel_size` 8 (unused) |
| `static_avoidance_planner` | 20 Hz | `/behavior_strategy`, both odom topics, both waypoint topics, `/map` | `/planner/avoidance/otwpnts`, remapped in the launch to `/planner/avoidance/static_otwpnts` | Same names; used: `kernel_size` 8, `post_*`, `spline_scale`, `evasion_dist`, `spline_bound_mindist` |
| `start_planner` (v2) | 20 Hz | `/behavior_strategy` (result unused), both odom topics, both waypoint topics, `/move_base_simple/goal`, `/save_start_traj`, `/map` | `/planner/start_wpnts` | `start_target_m` 1.0 (v2 ignores it in the path). Fixed: scale 0.8, kernel 4 |
| `start_spline_node` (v1) | 20 Hz | As v2, without goal and save topics | `/planner/start_wpnts` | `start_target_m` 1.0 |
| `recovery_spliner_node` | 40 Hz | Both odom topics, both waypoint topics, `/planner/avoidance/otwpnts`, `/map` | `/planner/recovery/wpnts`, `/planner/ot_blended_recovery/wpnts` | `blend_start_dist_m` 1.0, `blend_hold_max_sec` 0.5, `min_candidates_lookahead_n` 20, `num_kappas` 20, `spline_scale` 0.8, `kernel_size` 5, `smooth_len` 1.0 |
| `dynamic_avoidance_node` | 20 Hz | `/tracking/obstacles`, `/opponent_prediction/obstacles`, `/opponent_prediction/obstacles_pred`, both odom topics, `/global_waypoints`, `/global_waypoints_scaled`, `/global_waypoints_updated`, `/behavior_strategy`, `/ot_section_check`, `/map`. Stored but unused in the original: `/mpc_controller/ego_prediction`, `/opponent_trajectory` | `/planner/avoidance/otwpnts` (only with a path), `/planner/avoidance/merger` (`Float32MultiArray`; cast to f32) | `evasion_dist` 0.3, `obs_traj_tresh` 1.0, `spline_bound_mindist` 0.3, `lookahead_dist` 10, `back_to_raceline_after` 8. Fixed: kernel 1 |
| `waypoint_updater` | 1 Hz | `/car_state/odom_frenet`, `/state_machine`, `/global_waypoints_scaled`, `/global_waypoints` | `/global_waypoints_updated` | `update_waypoints` true, `speed_offset` 0.0 |
| `local_planning` | On each `/scan` | Global topic (depth 1, TRANSIENT_LOCAL, RELIABLE), odom topic and `/scan` (depth 10) | Local topic (depth 1, TRANSIENT_LOCAL, RELIABLE) | Load with `LocalPlanningParams::from_ros_yaml` on `stack_master/config/local_planning.yaml`. Topic names are `scan_topic`, `odom_topic`, `global_topic`, `local_topic`, handled by the node layer and not by the Rust struct. The yaml overrides code defaults: `trigger_range` 10 (8), `margin` 0.1 (0.2) |

Moving code later: `interp.rs`, `savgol.rs`, `tph.rs`, `ccma.rs`, `grid_filter.rs` and `np.rs` are general and could move to `unicorn-core`. `get_frenet` per-sample cost is the first thing to look at if planning time matters.

## 7. ROS 2 nodes

All eight executables are in `ros/src/bin/`. Build: `docker/run.sh ros/build.sh --bin <executable>`. They build with no warnings. Each node is single-threaded on a `LocalPool`, and no planning call blocks for long (section 4). Shared helpers are `planner_node` at the end of `ros/src/lib.rs`.

| Executable | Source | Default node name | Rate |
|---|---|---|---|
| `recovery_spliner_node` | `recovery_spliner_node.rs` | `recovery_spliner_node` | 40 Hz |
| `start_spline_node_v2` | `start_spline_node_v2.rs` | `start_spline_node_v2` (launch: `start_planner`) | 20 Hz |
| `static_avoidance_node` | `static_avoidance_node.rs` | `static_avoidance_planner` | 20 Hz |
| `update_waypoints` | `update_waypoints.rs` | `waypoint_updater` | 1 Hz |
| `spliner_node` | `spliner_node.rs` | `spliner_node` | 20 Hz |
| `start_spline_node` | `start_spline_node.rs` | `start_spline_node` | 20 Hz |
| `dynamic_avoidance_node` | `dynamic_avoidance_node.rs` | `dynamic_avoidance_node` | 20 Hz |
| `local_planning` | `local_planning.rs` | `local_planning` | on each scan |

**Topics and parameters** are in the table in section 6, with these marker topics added.

| Executable | Marker topics kept (one line per path) |
|---|---|
| `recovery_spliner_node` | `/planner/recovery/markers`, `/planner/ot_blended_recovery/markers` |
| start nodes | `/planner/start_wpnts/markers` |
| `static_avoidance_node`, `spliner_node` | `/planner/avoidance/markers` |
| `dynamic_avoidance_node` | `/planner/avoidance/markers_sqp` |
| `update_waypoints` | `/updated_waypoints_marker` |
| `local_planning` | `/local_waypoints/markers` |

`markers:=false` turns these off.

**QoS**, copied from each original:

| Topics | QoS |
|---|---|
| All subscriptions and publications in the racing-stack nodes, including `/global_waypoints` (its publisher is volatile) | Reliable, volatile, depth 10 |
| `/map` subscription | Reliable, transient-local, depth 1 (`latched_qos`) |
| `local_planning` global waypoints in, local waypoints out | Reliable, transient-local, depth 1 |
| `local_planning` odom and scan in | Reliable, volatile, depth 10 |

`local_planning`'s global subscription will not match a volatile publisher such as `global_republisher`. That is true of the original too. Its scan subscription is reliable and will not match a best-effort `/scan` publisher, also as in the original.

**Launching `update_waypoints`.** `race.launch.xml` starts it from `lane_change_planner` or `sqp_planner` depending on `ot_planner`, but there is now one binary. `ros/` is a cargo project with no ament package, so `pkg=` cannot find any of these binaries until they are installed. Once they are in one package (for example `lib/unicorn_nodes/`), both launch groups should use:

```xml
<node pkg="unicorn_nodes" exec="update_waypoints" name="waypoint_updater" output="screen"/>
```

The groups are mutually exclusive, so only one instance runs. Keeping the old `pkg=` names would instead need the binary symlinked into `lib/lane_change_planner/` and `lib/sqp_planner/`. No launch file was changed or run.

**Parameters.**

- Overrides come from `-p` or `--params-file`, and defaults show in `ros2 param`.
- Out-of-range or wrongly typed overrides at startup exit with a clear error, matching the original's descriptors.
- Runtime changes work through `ros2 param set`, except in `local_planning`, whose original has no callback.
- Differences from `rclpy`: r2r cannot refuse a set, so a bad value reports success, logs a warning and is ignored by the planner, while `ros2 param get` shows the bad value. The 0.001 step in the descriptors is not enforced, and integers are accepted for double parameters.
- `spliner_node` keeps the original's rule that later changes build on stored derived values, through `SplinerParams::rebase_on`, added to the crate. A new golden case checks this against Python, and a mutation of it fails the test.

**Smoke test.** A throwaway script in docker (`ROS_DOMAIN_ID=13`, Cyclone DDS) ran the real binaries, fed each one a case recorded from the original Python over real topics, and compared the output with the fixture. 18 of 18 checks passed.

| Check | Result |
|---|---|
| `spliner_node` (`static_right_b`) | 128 points, max error 3.6e-15, `ot_side` and frame match |
| `static_avoidance_node` with the launch's remap (`static_left_mid`) | 211 points on `/planner/avoidance/static_otwpnts`, 6.3e-11 |
| `start_spline_node` (`v1_line`) | 89 points, 1.4e-14 |
| `start_spline_node_v2` with `-r __node:=start_planner` (`v2_three_clicks`) | 110 points, 6.6e-14; empty after `/save_start_traj`; appears as `/start_planner` |
| `recovery_spliner_node` (`blended_fresh`) | Recovery 103 points 1.0e-13, blended 111 points 1.1e-13; blended goes empty once the OT path is stale; measured 40.0 Hz |
| `dynamic_avoidance_node` (`ot_sector1_flag_forced_true`) | 132 points, 7.4e-13; merger matches within f32 precision |
| `update_waypoints` | Speed overwritten with 3.3 m/s after the 2 s hysteresis, neighbouring waypoints unchanged, frame kept |
| `local_planning` with the real `local_planning.yaml` and latched topics (`no_track`) | 21 points, 1.8e-15 |
| Bad input | `spliner_node` survives a NaN obstacle; `ros2 param get` and `set` work, and an out-of-range set is logged and ignored |
| Bad startup parameters | `static_avoidance_node`, `spliner_node` and `local_planning` exit with a clear error |

**Left out.**

- Marker topics that the planner library does not expose: `/planner/avoidance/considered_OBS`, `/planner/avoidance/propagated_obs`, `/planner/avoidance/spline_samples`, `/planner/recovery/spline_samples`, `/planner/recovery/lookahead_point`, `/planner/recovery/checkpoints`, `/spline_sample_points`, `/local_planning/candidates`.
- Latency topics, as in section 2.
- Per-point cylinders that encoded speed as height are now one line. Any RViz config showing those topics still works but no longer shows speed.

No marker topic is read as data: a search of `unicorn-racing-stack` and `creating_autonomous_car` found these names only in the nodes that publish them.

**Not exercised.**

- These nodes have not run alongside the real stack, simulator, or each other, and no launch file was run. The inputs were synthetic messages built from map `f` data.
- `local_planning`'s avoidance and trailing modes cannot be reached over ROS, because perception is the empty skeleton. They were tested only in the crate.
- Throttled `Err` logging from `step()` was not triggered, since the NaN case returned no error at that point. Runtime parameter changes were tried only on `spliner_node`; the same `watch_params` helper serves the other nodes.
- Only Cyclone DDS was tested. `use_sim_time` is not supported: nodes use system time, which matches the stack's `use_sim_time: false`.

## 8. Fixes

Every flag defaults to `false`. With all flags off, the 11 golden parity tests pass with no test or fixture changed for this phase. Each flag is a field on the crate's params struct and a ROS parameter of the same name on the node, read at startup: a later `ros2 param set` is logged and ignored. Tests are in `crates/unicorn-planner/tests/fixes.rs`, plus one unit test in `dynamic_avoidance.rs`. Numbers are from map `f`, off versus on, with the same inputs.

| Flag | Struct path | Node | Reachable in default launch? |
|---|---|---|---|
| `fix_waypoint_sync` | `update_waypoints::UpdateWaypointsParams` | `update_waypoints` | **Yes.** The node runs by default. It only acts in `GB_TRACK` after the 2 s hold, when the car lands on the seam waypoint |
| `fix_recovery_smooth` | `recovery::RecoveryParams` | `recovery_spliner_node` | Node yes, effect **no**: output is identical at the default `smooth_len` of 1.0, and nothing in the launch overrides it |
| `fix_spliner_obs_propagation` | `spliner::SplinerParams` | `spliner_node` | **No** |
| `fix_spliner_pre_apex` | `spliner::SplinerParams` | `spliner_node` | **No** |
| `fix_dynamic_index` | `dynamic_avoidance::DynamicParams` | `dynamic_avoidance_node` | **No** |
| `fix_dynamic_wrap` | `dynamic_avoidance::DynamicParams` | `dynamic_avoidance_node` | **No** |

`ot_planner:=spliner` does not start `spliner_node` either. Neither `race.launch.xml` nor `ros/launch/race_sim.launch.xml` has a group for that value: the state machine would listen, but nothing would publish. `dynamic_avoidance_node`'s original also crashes at startup (bug 1), so these four flags only matter if someone starts those nodes by hand.

| Flag | Defect | Change | Test | Before → after | Known risk |
|---|---|---|---|---|---|
| `fix_waypoint_sync` | `update_waypoints.py:109-110`, bare expressions | At index 0 or last, write the speed to both ends | `waypoint_sync_keeps_the_seam_equal` | Car at the last waypoint at 5 m/s: first 2.10, last 5.0 → both 5.0. Elsewhere on the lap: identical | Small effect: 1 of 778 waypoints. Consumers drop the last waypoint, so the gain is that waypoint 0 also learns from a sample landing on the last index. Effect on lap time not measured |
| `fix_recovery_smooth` | `recovery_spliner_node.py:402`, only y scaled | x scaled too | `recovery_smooth_scales_both_axes_and_changes_nothing_at_the_default` | At `smooth_len` 1.0: identical at 60 poses. At 3.0: path differs at 31 of 60 poses | Only a small gain in making the parameter effective: `smooth_len` 0 and 3 give the same path at 19 of 60 poses off, 18 on. Any tuned non-default value would need retuning |
| `fix_spliner_obs_propagation` | `spliner_node.py:514,580`, message mutated | Predict on a copy | `held_obstacle_is_not_advanced_again`, `propagation_error_by_tracker_rate` | Same message over 5 ticks: 26.45→28.25 m → stays 26.45 m. Error against a true 3 m/s obstacle, mean/max: 10 Hz tracker 0.600/0.750 → 0.375/0.450 m; 20, 25 and 40 Hz: **no change** | At the configured 40 Hz (`rate_tracking`) it changes nothing. It only helps if the tracker stalls or runs under 20 Hz. On a stalled tracker the prediction stops advancing, where the off behaviour happened to keep moving |
| `fix_spliner_pre_apex` | `spliner_node.py:213-214`, `min` lets knots reverse | Keep `dist0 > dist1 > dist2` in 0.5 m steps, floors 1.5, 1.0, 0.5 | `pre_apex_knots_always_increase` | Report's input raises → plans a 128-waypoint path. Over 4096 settings in range: 3416 non-increasing → 0. Defaults unchanged | Settings that used to work can change: any `dist1 > dist0 - 0.5` is lowered, for example 4/4 becomes 4/3.5. Also raises `dist0` under 1.5 |
| `fix_dynamic_index` | `dynamic_avoidance_node.py:401-402`, flattened `argmin` | Search the `s` column | `index_is_doubled_with_the_flag_off_and_true_with_it_on`, `dynamic_index_scan` | `s_start=14`: index 280 → 140. 480 scanned inputs: 123 differ; path gained 23, lost 19, opposite side 20. Obstacle (s=7, d=-0.3, length 1 m), car at s=3: none → path. Obstacles of 0.4 m: identical, because both take the `s_center` fallback | Reads the right waypoints, but path count barely moves and paths can be lost. Whether it races better is unknown without a closed-loop run |
| `fix_dynamic_wrap` | `dynamic_avoidance_node.py:470,493,547`, unwrapped `s`, `(s, d)` sorted apart from `(x, y)` | Wrap `s` before Cartesian; keep samples in order | `dynamic_wrap_over_the_finish_line` | 96 inputs around s=0: paths 23 → 23 (gained 12, lost 12). End short of the obstacle: 12 → 0. End past it and back on the line: 11 → 23. Max `s_m` vs `(x, y)` mismatch: 8.68 → 0.00 m, `d`: 1.897 → 0.000 m. Merger end for an obstacle at s=0.2: 77.58 → 8.51 | The 12 lost are all the obstacle at s=74, whose off paths aimed at an extrapolated target; with the flag on, the correct target fails the map check and those inputs give no path. `s_m` now wraps within a path instead of increasing, so a consumer assuming increasing `s` would need checking |

Real-ROS check in docker (`ROS_DOMAIN_ID=13`), off versus on through the actual binaries, all passing:

- `update_waypoints`: first and last speeds 2.100/5.000 off, 5.000/5.000 on.
- `spliner_node` with `pre_apex_dist1:=6.0 pre_apex_dist2:=7.0`: off gives no paths and 4 throttled error lines in 4 s while staying alive, which also exercises the throttled logging section 7 listed as untested. On gives paths and no errors.
- `dynamic_avoidance_node` near the line: no path off, a path on.
- A flag is readable with `ros2 param get`, a runtime set is ignored with a warning, and a wrongly typed flag exits at startup.

**Not fixed.**

- `more_space` in `dynamic_avoidance_node` (`:340-345`) returns no side when **both** sides have room, so wide sections get no path. This is a common cause of empty results, on and off: 73 of 96 wrap-scan inputs are empty with the flag on. I read the cause from the gaps at several scanned points and did not count it per input. You did not list it, and it would change much more behaviour, so it needs its own decision.
- An obstacle straddling the finish line (`s_end < s_start`) still gives an empty `s_avoidance`. Neither flag touches that (`:431-435`).
- `v=2` on static and start paths (bug 12), which may be intended.

**Unverified.** No closed-loop run was done with any flag, so none of these is shown to improve racing. Only `fix_waypoint_sync` can change the default launch's behaviour at all, and its effect on lap time is unmeasured. `integration-race` has not wired these flags yet, and `race.rs` still uses `Params::default()`, so they are all off there.
