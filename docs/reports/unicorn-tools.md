# unicorn-tools

Utility nodes and tools. The library is ROS-free. Its ROS 2 nodes have been smoke tested in docker (section 7); nothing has run on the car.

Three behaviours to look at first, all preserved as PORTING.md requires, all yours to decide:

1. **`simple_mux` has no deadman for autodrive.** Once button 5 is pressed, autodrive stays selected until button 4 is pressed. Releasing every button changes nothing, and neither does the all-zero `Joy` that `elrs_joy` sends on signal loss. The car stops only if `in_topic` commands go stale for 1 s. See Bugs, item 1.
2. **`sector_tuner` compounds speed scaling until the second `/global_waypoints` message arrives.** See Bugs, item 8.
3. **`vesc_calibration` keeps publishing its speed for about 2.5 s after a deadman abort.** See Bugs, item 19.

## 1. Ported

`UNICORN` = `unicorn-racing-stack`, `CAC` = `creating_autonomous_car`. Line counts are the originals'.

| Original | Lines | Rust module | Coverage |
|---|---|---|---|
| `stack_master/scripts/simple_mux_node.py` (UNICORN and CAC) | 163 / 132 | `stack_master::simple_mux` | Full. `MuxFlavor` selects the stack |
| `controller/controller/estop.py` (UNICORN and CAC) | 46 / 39 | `stack_master::simple_mux::EStop` | Full. Not previously ported, and the mux needs it |
| `stack_master/scripts/keyboard_joy_node.py` (UNICORN and CAC) | 124 / 118 | `stack_master::keyboard_joy` | Logic. The node layer feeds key events |
| `stack_master/scripts/global_velocity_planner.py` | 148 | `stack_master::global_velocity_planner` | Config, limits, csv text, ax profile. `calc_vel_profile` is a seam |
| `stack_master/scripts/vesc_calibration_node.py` | 814 | `stack_master::vesc_calibration` | Sequence as a state machine, fit, paths, yaml rewrite. No service or parameter clients |
| `stack_master/scripts/finish_map.py` (UNICORN and CAC) | 388 / 216 | `stack_master::finish_map` | Names, commands, PGM to PNG, yaml fix. No service chain |
| `stack_master/scripts/imu_mount_calibration.py` | 150 | `stack_master::imu_mount_calibration` | Full |
| `stack_master/scripts/carto_metrics.py` | 146 | `stack_master::carto_metrics` | Text from a metrics response |
| `frenet_conversion_server_node.py` | 134 | `frenet_conversion_server` | Full |
| `frenet_odom_republisher_node.py` | 83 | `frenet_odom_republisher` | Full |
| `sector_tuner/sector_tuner.py` | 316 | `sector_tuner` | Full, without markers |
| `sector_tuner/sector_slicer.py` | 219 | `sector_tuner::{SlicerState, slicer_yaml, resolve_source_dir}` | Computation only |
| `overtaking_sector_tuner/ot_interpolator.py` | 478 | `overtaking_sector_tuner` | Full, without markers |
| `overtaking_sector_tuner/ot_sector_slicer.py` | 231 | `overtaking_sector_tuner::ot_slicer_yaml` | Computation only |
| `lap_analyser/lap_analyser.py` | 412 | `lap_analyser` | Full. Marker contents are returned as data |
| `odom_calib/{util,gt,calibrate,fusion,evaluate,report}.py` | 70, 76, 253, 119, 101, 145 | `odom_calib::{util,gt,calibrate,fusion,evaluate,report}` | Full |
| `odom_calib/online_tuner_node.py` | 287 | `odom_calib::online_tuner` | Full |
| `odom_calib/run.py` | 121 | `odom_calib::pipeline` | Everything after reading the bag, without plots |
| `odom_calib/ros/analyze_ekf.py` | 108 | `odom_calib::evaluate::{anchor_metrics, umeyama_ape}` | Metrics only |
| `pitwall/__init__.py`, `src/pitwall.cpp` | 76, 130 | `pitwall` | Naming rules and a `Telemetry` trait. Publishers are for the node layer |
| `pitwall/scripts/monitor_node.py` | 100 | `pitwall::{parse_proc, RecorderMonitor}` | Arithmetic. Not the `/proc` scan |
| `sensor/elrs_joy/elrs_joy/elrs_joy_node.py` | 680 | `elrs_joy` | Parser, filters, failsafe, stats. Hardware unverified |
| `TODO/.../steering_lookup/lookup_steer_angle*.py` | 91, 105 | `system_identification::steering_lookup` | Full, including `.npy` reading |
| `TODO/.../id_controller/controller_node.py` | 329 | `system_identification::id_controller` | All 7 experiments |

Added beyond the originals: `numpy.rs` holds NumPy and SciPy equivalents the crate needs (`interp`, `percentile`, `unwrap`, `gradient`, `corrcoef`, `lstsq`, `polyfit`, `savgol_filter`, `py_repr`). These are candidates to move to `unicorn_core::math`.

CAC comparison: `map_relay_node.py`, `pose_to_odom_node.py` and `finish_map.sh` are identical to UNICORN's. `set_initial_pose_node.py` differs only in `/initialpose` QoS (see section 6). The differences that matter are in the mux, the estop, `keyboard_joy` and `finish_map`, and all are covered by `MuxFlavor`.

## 2. Not ported

**ROS plumbing with no algorithm.** These have no library by design; their interfaces are in section 6.
- `map_relay_node.py`, `static_tf_publisher.py`, `pose_to_odom_node.py`, `set_initial_pose_node.py`, `finish_map.sh`, `parameter_event_handler.py` (two identical copies, 371 lines each, which only deliver parameter events).
- Node-layer parts of ported files:
  - `finish_map` service chain and subprocess execution
  - `vesc_calibration` parameter clients and `~/apply`, `~/save` plumbing
  - serial port open and reconnect in `elrs_joy`
  - `_find_pids` in the pitwall monitor
  - `_rebuild_for_next_use` in the slicers

**GUI and plots.**
- Matplotlib windows of both slicers. Slider and button effects are ported in `SlicerState`.
- `odom_calib/plotting.py` (154 lines).
- The figure part of `analyze_ekf.py`.
- `tools/make_report_html.py` (126 lines), which embeds those PNGs.
- `pitwall/src/pitwall_panel.cpp` (345 lines, Qt RViz panel). Its topics are in section 6.

**Debug output.** RViz markers of `sector_tuner`, `ot_interpolator` and `lap_analyser`; `lap_analyser` returns the marked points. Log text is also left out, except the ELRS 10 s stats lines and pitwall events.

**Not finished: `odom_calib/bag_io.py` (174 lines).** It needs an MCAP and CDR reader. No MCAP crate is in the local registry and no `.mcap` file exists in the workspace, so a reader could not be compared with anything. The seam is `odom_calib::BagData`. Until a reader exists, `run_pipeline` cannot run on a real bag from Rust.

**`global_velocity_planner`.** The library test passes the profile the original `vel_planner` computed. The node wires the trait to `unicorn-globalplan`, and the combination is checked in section 7.

**Demos.** `pitwall/scripts/demo_producer.py`, `src/demo_producer.cpp`.

## 3. Verification

Each fixture comes from running the original Python, via `baseline/gen_tools_fixtures.py`, with `rclpy` and message modules stubbed. Regenerate with `baseline/.env/bin/python baseline/gen_tools_fixtures.py [group]`. Run the tests with `CARGO_TARGET_DIR=target/unicorn-tools cargo test --release -p unicorn-tools`.

Result: **38 tests pass, 0 fail; `cargo clippy` is clean for this crate.** Five consecutive full runs passed before the last small hardening edit, and later runs passed after it.

| Module | Compared against the original on | Measured agreement |
|---|---|---|
| `simple_mux` + `EStop` | 83,664 combinations plus 240 random sequences (7,360 ticks), from both stacks | Exact, including NaN and stamps |
| `keyboard_joy` | 60 random key sequences, 3,524 ticks, both stacks | Exact |
| `elrs_joy` | 4,678 ticks, 3,088 `Joy` messages (see below) | Axes 1e-14 (fixture rounds to 15 digits), all else exact |
| `sector_tuner` | Map `f` table and 6 others, waypoint indices 0..799; 5 node sequences | Exact |
| Slicers and save paths | 9 GUI scripts through the real callbacks with stub matplotlib | Yaml byte-identical |
| `ot_interpolator` | Map `f`, 9 sector tables, including an `IndexError` case | Schedule 1e-15; blended xy 7.1e-15; resampled xy and v 5.2e-13; kappa 3.6e-11; s, d 5.0e-14 |
| Frenet server and republisher | Map `f`, 403 points, 300 s/d pairs, 300 odometry messages | 1.4e-14; closest index exact |
| `lap_analyser` | Map `f` s values with synthetic d, 22 laps, a logging restart, the divide-by-zero case | Lap time and max exact; average 1e-12; log lines byte-identical; telemetry matches |
| `odom_calib` pipeline | Synthetic 30 s run along map `f`'s raceline; 3 runs (full, no lag search, no ack + flipped servo) | Worst relative 2.4e-10; report text byte-identical; first 40 TUM lines identical |
| `online_tuner` | 5 cases: normal, straight, zero-twist, stale, no servo | Relative 1.6e-15; event lines identical |
| `vesc_calibration` | 15 scenarios on a virtual clock (aborts, re-press, no plateau, no odom, caps, NaN setpoint) | Commands 1e-12; numbers 5.9e-12; events identical; yaml byte-identical on the real `CAR/vehicle_config.yaml` |
| `finish_map` | Real `f.pgm`, 7 small or bad PGMs, 6 chain runs across both stacks | Decoded pixels identical (CRC of scanlines); commands identical |
| `imu_mount`, `carto_metrics`, planner shell | 5 IMU cases; 3 metric sets; SIM and CAR configs on map `f` | Printed text and csv byte-identical; ax profile exact |
| `steering_lookup`, `id_controller` | 2 real csv tables, 1 real npy table, 1,104 lookups; 12 experiment variants, 960 ticks each | 1e-13; 1e-15 |

**Mux test detail.**
- Table A has 38,304 cases: stack and config × 133 joystick shapes × 8 command ages × 6 clock advances, without estop inputs. It covers exact freshness boundaries, short button and axis arrays, truthy values such as 2 and -1, NaN axes, and both sources.
- Table B has 45,360 cases: 14 configs × 4 joysticks × 3 ages × 2 clocks × 15 scans × 9 odometries.
- I checked the tests can fail by mutating the Rust mux in 15 ways; 13 were caught. The other 2 do not change behaviour: the closing-speed floor is unreachable inside the 70° cone at v > 0.1, and the `is_finite` check is redundant with the comparison that follows it.
- An earlier round of mutation exposed weak estop cases (the cone and the v gate went untested), so I added scans around the cone edge and a longer TTC threshold.
- Reading the sources also caught an error in my own first generator: it ran the CAC mux with UNICORN's estop. Each mux now uses its own stack's estop.

**ELRS test detail.** Scenarios cover stick sweeps, LB bands and debounce, RB stability and jerk blocks, CRC errors, bad ranges, garbage, split frames, CRC off, signal loss and relink, 10 s stats, inverted layouts, and random streams. A separate test feeds arbitrary bytes and asserts no panic and a bounded buffer.

**Unverified. Please read this.**
- **Nothing has run under ROS 2 or on hardware.** rclpy semantics are stubbed: executor ordering, QoS, real clocks, `get_subscription_count`.
- **`elrs_joy` hardware behaviour is unverified:** real serial timing, FT232 behaviour, real receivers, and whether the filters suit real sticks. Only byte parsing is tested.
- **`odom_calib` has never seen real data**, because the workspace has no bag. The inputs are synthetic.
- **`vesc_calibration`'s sequence is verified only on a virtual clock.** The fixture ran the original's thread synchronously, so real thread interleaving is not covered.
- **`tf_transformations` is not installable here.** `euler_yaw` is compared with a copy of the published algorithm in the generator, not the package.
- **`ParameterEventHandler` is stubbed.** Parameter events are delivered by calling `dyn_param_cb` directly.
- **`lap_analyser` log files are captured by a fake `open`,** so the original's file handling did not run.
- **Different numerical methods.** `lstsq`, `polyfit` and `savgol_filter` use one-sided Jacobi SVD rather than LAPACK. `se2_align` uses the closed-form 2-D rotation rather than an SVD. `InterpolatedUnivariateSpline` (FITPACK) is replaced by `CubicSpline` not-a-knot. Tolerances are in the table above.
- **Deflate output differs from zlib's** (see section 4). The decoded image is identical.
- **NumPy version.** The estop compares ranges in `float32`, as NumPy does here (2.2.6). The car's NumPy version is not checked.

**Deliberate differences on invalid input.** The original raises and its node dies; the port returns `Result`, `Option` or NaN:
- sector gaps, schedule overruns, too-short or non-increasing splines
- zero servo gain, zero lap samples
- bad ELRS layouts, which are rejected at construction rather than at first publish, and negative layout indices, which Python would wrap
- empty waypoints in `lap_analyser`, and lookup columns that are all NaN
- a too-short `rpy` list in `imu_mount`, which falls back rather than raising `IndexError`

## 4. Measured improvements

Command, on the same inputs:

```
CARGO_TARGET_DIR=target/unicorn-tools cargo build --release -p unicorn-tools --example timing
taskset -c 12 target/unicorn-tools/release/examples/timing      # 5 runs
taskset -c 12 baseline/.env/bin/python baseline/time_tools.py   # 3 runs
```

Values are min / median / max per call. The machine was shared with other builds, with a load average of 38 to 49 on 32 cores, and an earlier pass on another core varied by up to 4× between runs for the smallest operations, so treat the ratios as approximate.

| Operation | Rust | Python | Median ratio |
|---|---|---|---|
| Mux tick, no estop | 10 / 10 / 10 ns | 10.1 / 10.2 / 10.3 µs | ~1,070× |
| Mux tick, estop over 1,080 clear beams | 4.51 / 4.53 / 4.56 µs | 49.5 / 50.4 / 50.7 µs | 11× |
| Sector tick, 778 waypoints | 4.03 / 4.04 / 4.06 µs | 1,063 / 1,070 / 1,132 µs | 265× |
| OT reinterpolation, both sectors flagged | 4.79 / 4.80 / 4.81 ms | 394 / 397 / 406 ms | 83× |
| Frenet odometry, one message | 6.87 / 6.87 / 6.90 µs | 143 / 150 / 150 µs | 22× |
| Lap analyser, one odometry message | 784 / 786 / 791 ns | 3.35 / 3.42 / 3.47 µs | 4.4× |
| ELRS tick with one frame | 70 / 70 / 71 ns | 15.0 / 15.2 / 15.6 µs | 216× |
| `odom_calib` pipeline, 30 s run | 17.9 / 18.0 / 18.5 ms | 43.6 / 44.3 / 44.7 ms | 2.5× |
| Online tuner tick | 147 / 148 / 152 µs | 1,016 / 1,022 / 1,093 µs | 6.9× |
| `f.pgm` to PNG | 3.35 / 3.35 / 3.37 ms | 12.8 / 12.9 / 13.0 ms | 3.8× |

How to read these:
- **rclpy is stubbed on the Python side and absent on the Rust side.** Neither includes real publishing or real clock calls, and the ROS 2 node layer will add its own costs. The Python numbers do include my stubs' clock calls, which inflates the tiny operations, especially the mux tick. Do not quote the 1,070× as a real-world speedup.
- **Where these loops matter:** the mux runs at 50 Hz and ELRS at 100 Hz, and Python already had ample margin at those rates. The useful gain is the OT reinterpolation, which is the only one long enough to stall a Python executor (about 400 ms).
- **One metric where Rust is worse:** PNG size. `f.pgm` becomes 6,458 bytes against zlib's 6,052 (+6.7%), both at level 9. The cause is the different deflate implementation; I did not investigate further.
- Memory and startup were not measured.

## 5. Bugs found in the original

All are preserved unless stated. "Reproduced" means shown by running the original under stubs, and the fixture carries it. "By reading" means not executed.

**Command path**

1. `stack_master/scripts/simple_mux_node.py:146`, `_handle_joy`. **Autodrive has no deadman.** Button 5 latches and only button 4 replaces it. Input: buttons `[0,0,0,0,0,1]`, then `[0,0,0,0,0,0]`, with fresh `in_topic` commands: the commands keep passing. The `elrs_joy` failsafe message (all zero) has no effect on the host. Reproduced. `vesc_calibration_node.py`'s docstring assumes this override exists only through the human button. **This is the item I would ask you to decide first.**
2. `simple_mux_node.py:143-144`. Joystick axes are not clamped or NaN-checked, and the steering clip is commented out (lines 109, 112), so `_clip` is dead code. Input: axes `[0, 2.0, 0, -3.0]` gives speed 8.0 m/s and steering -1.2 rad, above `joy_max_speed` and `servo_max_abs`. NaN axes forward NaN. Autodrive steering is also unclipped. Reproduced.
3. `simple_mux_node.py:144`. `human_drive` refreshes only while the button is held, so releasing it keeps the last command, at speed, until the 1 s freshness runs out. Reproduced.
4. `simple_mux_node.py:96`. `abs(dt)` accepts future stamps up to the threshold, and one threshold named `joy_freshness_threshold` governs autodrive too. Reproduced (a stamp 0.5 s ahead passes).
5. `controller/controller/estop.py:23`. A missing scan or odometry silently disables protection. A stale one is used indefinitely, since nothing checks its age. There is no latch, the estop only zeroes speed, and it is off by default (`use_estop` false in the launch files). Reversing is unprotected (`v <= 0.1`). Missing inputs reproduced; staleness by reading.
6. `creating_autonomous_car/controller/controller/estop.py:32`. The TTC logic is a `TODO`, and `if True:` zeroes speed on every command, so `use_estop` true means the car cannot move. The CAC mux (`simple_mux_node.py:90`) also publishes zero commands while idle, where UNICORN publishes nothing. Reproduced. Likely an intentional teaching stub. `use_estop` defaults to false in CAC's `low_level.launch.xml` and `middle_level.launch.xml`, so this applies only if it is turned on.
7. `stack_master/scripts/keyboard_joy_node.py:59`. Space sets speed and steer to zero, but `_loop` (line 81) recomputes both from held keys on the next tick, so Space does not stop the car while an arrow is held. The node also defaults to human mode with button 4 always set, so selecting the keyboard engages humandrive immediately. In CAC, `q` raises `KeyboardInterrupt` at line 66 inside pynput's listener thread; what that does to the node is unverified. Reproduced except the thread effect.

**Speed and trajectory**

8. `race_utils/f110_utils/nodes/sector_tuner/sector_tuner/sector_tuner.py:232`. `glb_wpnts_scaled = glb_wpnts_og` aliases without copying, so while they are the same object each 2 Hz tick scales already-scaled speeds. Reproduced with scaling 0.9 at waypoint 300, base 5.517 m/s: 4.965, 4.468, 4.022, 3.619 m/s. A scaling above 1 grows instead, up to `global_limit` per tick. It ends when the next `/global_waypoints` arrives; `global_trajectory_publisher.py:83` republishes every 2 s, so the window should be up to about 2 s after startup and after each `update_map`. The timing is by reading.
9. `sector_tuner.py:88`. `scaled_points_sp_pub` is created and `glb_wpnts_sp_scaled` is assigned, but nothing is ever scaled or published on `/global_waypoints_scaled/shortest_path`. By reading.
10. `sector_tuner.py:227`. `scaler` is unbound for a waypoint no sector covers, which raises `UnboundLocalError`. Input: Sector0 starting at 50, indices 0..49. Also `IndexError` if a later message is longer than the first. `n_sectors` is fixed at startup. `save_yaml` at line 126 runs before the clip, so unclipped values are saved. Reproduced.
11. `sector_slicer.py:117`, `ot_sector_slicer.py:124`. `int(slider.val) - 1` makes returning the slider to 0 select index -1. Input: slider 0, Select, Done gives `[-1, 0, 778]`, so Sector0 is `start: -1, end: 0`. Closing the window instead of Done (`sector_slicer.py:131`) leaves the list open-ended: `[0, 99]` yields one sector covering only the first 99 waypoints. Reproduced.
12. `overtaking_sector_tuner/ot_interpolator.py:201`. A flagged sector within `spline_len` of the end raises `IndexError`. Input: `(761, 770)` with `spline_len` 30. Reproduced.
13. `ot_interpolator.py:465`. A `/speed_sector_tuner` parameter event (line 136) between the converter tick and the first loop publishes `None`. By reading; the Rust port returns `None` for "publish nothing".
14. `ot_interpolator.py:346`. Output waypoints leave `psi_rad`, `d_right`, `d_left` and `ax_mps2` at 0. Line 251 evaluates at `i/10`, assuming 0.1 m spacing, while map `f` is about 0.09994 m. Reproduced; downstream effect not assessed.
15. `stack_master/scripts/global_velocity_planner.py:129-131`. The `_publishing` guard cannot work, because rclpy delivers the node's own message later, not inside `publish`, so each output triggers a recompute and republish on the same topic, indefinitely. Confirmed on the Rust node (section 7); the original itself was not run under ROS. Line 104 also hardcodes 0.1 m element lengths.

**Lap analysis**

16. `lap_analyser/lap_analyser.py:145`. The first-lap branch resets the timer but not the error accumulators, so lap 1's average includes everything before it. Reproduced.
17. `lap_analyser.py:228`. `ZeroDivisionError` on two wraps in a row after `/lap_analyser/start`. Reproduced. Also, line 211 counts any backward jump over 1 m as a lap (for example a localization jump), and `start_log_cb` (line 200) does not clear the distance and trajectory lists. By reading.

**ELRS**

18. `sensor/elrs_joy/elrs_joy/elrs_joy_node.py:486`. Failsafe resets LB and A but not `rb_published_state`. With RB held through a signal loss, the first frame after relink skips the phantom guards (line 425). Reproduced in scenario `relink_held`: RB stays 1 with a 508-count steering jump and zero blocks. Two minor points: line 300's buffer cap is unreachable, though the buffer stays bounded anyway; and a false sync byte with a plausible length consumes valid frames inside it (line 297), which the CRC catches at the cost of those frames, by reading.

**Calibration**

19. `stack_master/scripts/vesc_calibration_node.py:423`. The joystick abort sets a flag but leaves `cmd_speed`, and `_measure` (line 723) still runs. Reproduced: aborting at +0.25 s holds 0.88 m/s on the command topic until +2.76 s. The mux has taken over by then, so this reaches the car only if autodrive is re-selected in that window. `~/stop` zeroes immediately.
20. `vesc_calibration_node.py:441`. Python's `max(-cap, min(cap, NaN))` returns `+cap`, so a NaN `cmd_speed` commands +3 m/s. Reproduced in `nan_setpoint`. The Rust port preserves this deliberately. Also, `pause_time` (line 138) is declared and unused.
21. `race_utils/odom_calib/odom_calib/report.py:36,117,122`. The report contains fixed conclusions regardless of the data: "under-measures distance", "yaw RMSE ~100°", "On this 22 s clip". They were written for one bag, and appear for any input. Reproduced on the synthetic run.

**Others**

22. `TODO/system_identification/steering_lookup/steering_lookup/lookup_steer_angle.py:82`, `lookup_steer_angle_long_acc.py:96`. `np.interp` with descending knots does not interpolate. When the closest table entry is above the query, it returns the second-closest entry's steering, so the output is a step for about half of all inputs. Reproduced: `np.interp(1.8, [2,1], [10,20])` is 20, not 12.
23. `TODO/system_identification/id_controller/id_controller/controller_node.py:259-260`. The branch commented "decelerate to speed 1" commands `speed2`. Reproduced.
24. `stack_master/scripts/finish_map.py:304`. A short P2 file writes a corrupt PNG without error, and `maxval` (line 298) is otherwise ignored rather than scaled. Reproduced.
25. `race_utils/pitwall/scripts/monitor_node.py:44`. Whitespace-splitting `/proc/<pid>/stat` shifts fields if the process name contains a space. `pitwall/__init__.py:29` accepts Unicode letters in topic names where `src/pitwall.cpp:71` maps bytes, so the two differ on non-ASCII keys. The port follows Python. Reproduced for the parse failure.
26. `vesc_calibration_node.py`, `_write_yaml_gains`. A column-0 comment ending in `:` ends the `vesc/**` section, leaving later gains unwritten. Reproduced on a synthetic file; the real `CAR/vehicle_config.yaml` is unaffected.

**Fixed:** none change results for valid inputs. The only changes turn exceptions into errors, as listed in section 3.

## 6. Follow-ups for the ROS 2 node layer

Numbers after topics are QoS depth (default reliable, volatile unless stated).

**Plumbing-only nodes (no library)**

| Node | Interface |
|---|---|
| `map_relay_node` | Param `period` 3.0. Sub `/map`, pub `/map_relay`, both `OccupancyGrid`, RELIABLE, TRANSIENT_LOCAL, KEEP_LAST 1. Republish on receipt and every `period` s once a map exists |
| `static_tf_publisher` | Param `transforms` (list), and `<name>.{parent,child,xyz,rpy}`. Automatically declared overrides. Skip and log an entry missing a key; empty list publishes nothing. One static broadcast. Quaternion from `quaternion_from_euler(r,p,y)` |
| `pose_to_odom_node` | Param `child_frame_id` `base_link`. Sub `pose_in` (`PoseStamped`), pub `odom_out` (`Odometry`), 10. Copy header and pose. Covariance diagonal indices 0, 7, 35 = 0.01 and 14, 21, 28 = 1e6; the original notes zero covariance makes the EKF go NaN |
| `set_initial_pose_node` | Params `config_dir` `''`, `config_base` `localization_2d.lua`. Sub `/initialpose`, BEST_EFFORT, KEEP_LAST 10 in UNICORN; CAC uses default reliable 10, which UNICORN's comment says receives nothing from RViz. On message: `/finish_trajectory` with `trajectory_num` (starts at 1), then after 0.5 s `/start_trajectory` with `use_initial_pose` true, the pose, `relative_to_trajectory_id` 0. Increment `trajectory_num` on success |
| `finish_map.sh` | Two `ros2 service call`s: `/finish_trajectory` with id 0, `/write_state` with filename `$1` |

**`simple_mux`** (`SimpleMux`). `step(now_ns)` from a timer at `rate_hz` 50.0; publish only if `Some`.
- Params: `out_topic` `low_level/ackermann_cmd_mux/output`, `in_topic` `high_level/ackermann_cmd`, `joy_topic` `/joy`, `keyboard_joy_topic` `/joy_keyboard`, `ego_control_topic` `/ego/use_keyboard`, `scan_topic` `/scan`, `odom_topic` `/vesc/odom`, `joy_max_speed` 4.0, `joy_max_steer` 0.4, `joy_freshness_threshold` 1.0, `servo_min` 0.15, `servo_max` 0.85, `steering_angle_to_servo_offset` 0.5, `steering_angle_to_servo_gain` -1.2135, `use_estop` false, `sim` false, `use_keyboard` false, `estop_ttc_threshold` 0.35.
- Launch sets `in_topic` `/vesc/high_level/ackermann_cmd`, `out_topic` `/vesc/ackermann_cmd`.
- All subs and the pub are depth 10, except `scan_topic` with `qos_profile_sensor_data` (10 in CAC). Subscribe to scan and odom only if `use_estop`. CAC has no keyboard or ego topics.
- Convert stamps to `sec * 1e9 + nanosec` in `i64` so the freshness boundary stays exact.

**`keyboard_joy`**. Param `joy_topic` `/joy_keyboard` (CAC hardcodes `/joy`). Pub 10. Timer 0.02 s. pynput runs in the node.

**`global_velocity_planner`**. Params `racecar_version` `SIM`, `save_csv` false. Sub and pub `/global_waypoints` 10. Wire `VelProfilePlanner` to `unicorn-globalplan`. Decide about the self-feedback (bug 15) before writing this node.

**`vesc_calibration`**. Timer `1/cmd_rate` (50 Hz) calling `cmd_tick`; call `step` at `next_wake()` or on a fast timer.
- Topics: pub `cmd_topic` `/vesc/high_level/ackermann_cmd` 10, `~/expected_path` 1, `~/estimated_path` 1. Subs `odom_topic` `/car_state/odom` 20, `expected_odom_topic` `/vesc/odom` 20, `imu_topic` `/vesc/sensors/imu` 50, `joy_topic` `/joy` 10.
- Services `~/stop`, `~/reset`, `~/apply`, `~/save` (`Trigger`).
- Other params: `source_node` `/vesc/ackermann_to_vesc_node`, `sync_nodes` `['/vesc/ackermann_to_vesc_node', '/vesc/vesc_to_odom_node']`, `vehicle_config_path` `''`, `path_frame` `odom`, `save_config` false, and the fields of `VescCalibParams`.
- The node layer owns parameter clients: read gains (`apply_fetched_gains`), push `apply_plan()` to `sync_nodes`, `commit_applied()` if all accept, and rewrite the yaml with `write_yaml_gains`, keeping the toggle-and-rearm for `save_config`. The original used a reentrant group and `MultiThreadedExecutor`.

**`finish_map`**. Params `map_name` `my_map`, `maps_dir` `''` (required, exit otherwise), `resolution` 0.05. Sub `/goal_pose`, RELIABLE, VOLATILE, KEEP_LAST 10. Timer 0.1 s. Clients `/finish_trajectory`, `/write_state`, `/get_trajectory_states` (5 s wait; last absent in CAC). Sequence: get ids, finish, write pbstream with `include_unfinished_submaps` true, run `render_command`; on success convert with `pgm_to_png`, delete the PGM, apply `fix_yaml_image_path`; then run `rebuild_command` via `bash -c`, and shut down.

**`imu_mount_calibration`**. Params `imu_topic` `/vesc/sensors/imu`, `duration` 2.0, `yaw` NaN. Sub with sensor-data QoS. When `on_imu` returns true, resolve yaw (parameter, or `yaw_from_config` on `config/CAR/static_transforms.yaml`, or 0.0) and call `finish`, then print `yaml_block`.

**`carto_metrics`**. Client `/read_metrics`, 5 s wait, 3 s call timeout, `--watch SEC`. Report non-zero `status.code` as an error.

**`frenet_conversion_server`**. Param `PerceptionOnly` false. Sub `/global_waypoints` 10. Services from `service_names()` with `frenet_conversion_msgs` types. Rebuilds the converter on every message, which the republisher sends every 2 s.

**`frenet_odom_republisher`**. Sub `/global_waypoints` 10, `car_state/odom` 10. Pub `/car_state/frenet/odom` 10 (launch remaps to `/car_state/odom_frenet`), `/car_state/frenet/pose` 10. The output keeps the input's header, orientation and angular twist; set `child_frame_id` to the decimal index.

**`sector_tuner`**. Node name `speed_sector_tuner`, parameters from `speed_scaling.yaml` with automatic declaration, `save_yaml_path` from launch. `step()` at 0.5 s; pub `/global_waypoints_scaled` 10; the shortest-path publisher is unused. Markers at 1 s on `/sector_markers` 10, optional. Subs `/global_waypoints`, `/global_waypoints/shortest_path`, `update_map` (`Bool`), 10. Float range 0.0 to 2.0, step 0.01 on `global_limit` and `Sector<i>.scaling`. On a parameter event for this node call `on_params`, write the returned yaml, and reset `save_params`.

**`ot_interpolator`**. Node name `ot_sector_tuner`, parameters from `ot_sectors.yaml`. `step()` at 0.5 s. Subs `/global_waypoints_scaled`, `/global_waypoints`, `/global_waypoints/shortest_path` 10. Pubs `/global_waypoints/overtaking`, `/global_waypoints/overtaking/markers`, `/ot_sector_markers` 10. Parameter events for `/speed_sector_tuner` go to `on_speed_sector_params_changed`, for `/ot_sector_tuner` to `on_params`. A reinterpolation takes about 5 ms; run it off the executor only if you want the marginal gain.

**Slicers**. Params `save_dir` `''`. Subs `/global_waypoints`, `/global_waypoints/shortest_path` (OT), `/trackbounds/markers`, 10. Timer 0.5 s. A GUI drives `SlicerState`; `resolve_source_dir` picks where to write; then run `finish_sector.sh` if present.

**`lap_analyser`**. Param `loc_algo` `slam`. Subs `/state_marker` 10 (call `on_state_marker`; the node keeps the pose + 1.5 z), `/global_waypoints` 10, `/car_state/odom_frenet` 10, `/lap_analyser/start` (`Empty`) 10, `/car_state/odom` 10. Pubs `lap_data` 10, `min_car_distance_to_boundary` (`Float32`) 10, `lap_data_vis` 5, `lap_marker` 5. Append `log_lines` to `data/lap_analyzer_<ddmm_HHMM>.txt`, first line `Laps done on <date>`. Handle `LapError::NoDatapoints` by logging.

**`pitwall`**. Implement `Telemetry` with lazily created publishers, `Float64` on `scalar_topic` and `String` on `event_topic`, depth 50, skipping when `get_subscription_count()` is 0. Prefix from `PITWALL_TOPIC_PREFIX`. Monitor: param `watch_cmdline` `bag record`, 1 s timer, logs `monitor/recorder_cpu_percent`, `monitor/recorder_rss_mb`, `monitor/system_load1`; it finds pids by `/proc/*/cmdline` substring, excluding `monitor_node`.

RViz panel topics, if rebuilt: pubs `/sim/remove_opponent`, `/sim/clear_obstacles` (`Empty`), `/sim/opp_speed_delta` (`Float32`), `/sim/opp_mode`, `/vp/inject_mode` (`String`), `/sim/ego_lidar_enable`, `/sim/opp_lidar_enable`, `/ego/use_keyboard` (`Bool`), all 10. Subs `/state_machine` (`String`, 1), `/pitwall/events` (`String`, 50).

**`online_tuner`**. Params are the fields of `OnlineTunerParams`, plus `odom_topic` `/car_state/odom` (30), `core_topic` `/vesc/sensors/core` (50), `servo_topic` `/vesc/sensors/servo_position_command` (50). `on_tick` every `publish_period` 1.5 s. Stamp at receipt on the node clock, as the servo message has no header. Pass `msg.state.speed` as eRPM.

**`elrs_joy`** (`ElrsJoy`). Timer `1/publish_rate` (100 Hz) calling `spin_once(bytes, now)`, with the bytes read non-blocking from `port` `/dev/ELRS_FT232` at `baud_rate` 420000, 8N1.
- Pubs `joy` 10, `~/debug_channels` (`Int32MultiArray`) 10, `~/debug_stats` (`String`) 10. Publish `joy()` and then `failsafe_joy()` per the flags, in that order; `debug_channels` from `channels` when `published_joy`.
- On a serial error call `on_serial_error()`, close, and retry every 1 s.
- `elrs_joy.launch.xml` overrides defaults, for example `axes_invert [1.0, -1.0]`, `button_joy_indices [0, 4, 5]`, `button_crsf_channels [7, 5, 6]`, `button_invert [1, 0, 0]`. The fixture's layout scenario differs from that exact set, so test the launch layout before the car.
- `debug_stats` key order differs from Python's (sorted) because `serde_json` sorts. Values are identical.
- Hardware test needed: this module is unverified on a real receiver.

**`id_controller`**. Param `experiment` 5 and the fields of `IdParams`. Timer 1/30 s calling `step(params, t)`. Pubs `drive_topic`, `/vesc/commands/motor/speed`, `/vesc/commands/servo/position`, `/vesc/commands/motor/current`, `/vesc/commands/motor/brake`, 10.

**`steering_lookup`**. `cfg/<model>_pacejka_lookup_table.csv` or `.npy`. Library only, no node.

**Move to `unicorn-core` later:** `numpy.rs`. `DriveStamped` could replace the reduced `msgs::AckermannCmd` where the steering velocity and frame must survive. I used `serde_json`'s `float_roundtrip` as a dev-dependency feature because the default parser can be 1 ULP off on fixture values; any other crate comparing exactly against JSON fixtures has that risk.

## 7. ROS 2 nodes

All 17 executables are in `ros/src/bin/`, and all were started and exercised in docker on `ROS_DOMAIN_ID=16`: **103 checks passed, 0 failed**, on the final build. The test harness was a throwaway script, not kept in the project. Nothing has run on the car or against the real peers.

**Executable names.** Names follow the launch files: `frenet_conversion_server_node`, `frenet_odom_republisher_node` and `online_vesc_tuner`. Scripts launched as `*.py` drop the suffix (`simple_mux_node`, not `simple_mux_node.py`), so launch files need that edit. Launch files also set the node name.

**Launch edits needed.** These launch entries name a `.py` script; the Rust executable has no suffix. Line numbers are in the original files, and the `pkg` attribute will also need to point to wherever the Rust binaries get installed.

| Launch file:line (under `unicorn-racing-stack/`) | Current `exec` | Rust executable |
|---|---|---|
| `stack_master/launch/low_level.launch.xml:49` | `static_tf_publisher.py` | `static_tf_publisher` |
| `stack_master/launch/low_level.launch.xml:87` | `keyboard_joy_node.py` | `keyboard_joy_node` |
| `stack_master/launch/low_level.launch.xml:91` | `simple_mux_node.py` | `simple_mux_node` |
| `stack_master/launch/localization.launch.xml:36` | `map_relay_node.py` | `map_relay_node` |
| `stack_master/launch/localization.launch.xml:72` | `set_initial_pose_node.py` | `set_initial_pose_node` |
| `stack_master/launch/localization.launch.xml:77` | `pose_to_odom_node.py` | `pose_to_odom_node` |
| `stack_master/launch/mapping.launch.xml:48` | `pose_to_odom_node.py` | `pose_to_odom_node` |
| `stack_master/launch/vesc_calibration.launch.xml:77` | `vesc_calibration_node.py` | `vesc_calibration_node` |
| `race_utils/pitwall/launch/record.launch.py:55` | `monitor_node.py` | `monitor_node` |

`global_velocity_planner.py` and `imu_mount_calibration.py` are installed by `stack_master/CMakeLists.txt` but started by no launch file, so they need no launch edit; anyone running them by hand drops the suffix. All other executables already match their launch names.

QoS is depth 10, reliable, volatile unless stated.

| Executable (node name) | In | Out | Parameters | Smoke test confirmed |
|---|---|---|---|---|
| `simple_mux_node` (`simple_mux`) | `in_topic`, `joy_topic`, `keyboard_joy_topic`, `ego_control_topic`; if `use_estop`: `scan_topic` (sensor data), `odom_topic` | `out_topic` | As section 6 | Idle silence, autodrive forwarding with all fields, 49.5 Hz, staying in autodrive after release, stale gives zero, human wins, source switching, estop zeroes speed only, zero gain exits with an error |
| `frenet_conversion_server_node` (`frenet_conversion_server`) | `/global_waypoints`; 4 services | | `PerceptionOnly` | All 4 services against Python values on map `f` (1e-9), default response without a trajectory, mismatched arrays survive, perception names |
| `frenet_odom_republisher_node` (`frenet_odom_republisher`) | `/global_waypoints`, `car_state/odom` | `/car_state/frenet/odom`, `/car_state/frenet/pose` | | Silent without waypoints; matches Python (1e-9); keeps header and angular twist |
| `sector_tuner` (`speed_sector_tuner`) | `/global_waypoints`, `/global_waypoints/shortest_path`, `update_map` | `/global_waypoints_scaled`, `/sector_markers`, `/parameter_events` | `speed_scaling.yaml`, `markers` | Exact match with Python, including first-message compounding; live parameter change; event published; yaml save; `update_map`; missing parameters exit with an error |
| `ot_interpolator` (`ot_sector_tuner`) | `/global_waypoints`, `/global_waypoints_scaled`, `/global_waypoints/shortest_path`, `/parameter_events` | `/global_waypoints/overtaking`, `.../markers`, `/ot_sector_markers`, `/parameter_events` | `ot_sectors.yaml`, `markers` | Output matches Python on map `f` (3.7e-13, 765 waypoints); live `yeet_factor`; keeps publishing after a sector event |
| `lap_analyser` (`lap_analyser`) | `/state_marker`, `/global_waypoints`, `/car_state/odom_frenet`, `/car_state/odom`, `/lap_analyser/start` | `lap_data`, `min_car_distance_to_boundary`, `lap_data_vis` (5), `lap_marker` (5), `/pitwall/lap/*`, `/pitwall/events` | `loc_algo`, `data_dir` (new), `markers` | Laps, min distance from lap 2, text at the state marker's pose + 1.5 z, log file, survives the zero-sample lap |
| `map_relay_node` | `/map` (latched) | `/map_relay` (latched) | `period` | Latched input, periodic republish, late joiner |
| `pose_to_odom_node` | `pose_in` | `odom_out` | `child_frame_id` | Remaps, header, covariance |
| `static_tf_publisher` | | `/tf_static` (latched) | `transforms`, `<name>.*` | Real `CAR/static_transforms.yaml`: all 3 transforms, quaternion |
| `set_initial_pose_node` | `/initialpose` (best effort, 10) | Clients `/finish_trajectory`, `/start_trajectory` | `config_dir`, `config_base` | Against fake services: call order, arguments, 0.501 s delay, second click uses id 2 |
| `global_velocity_planner` (`global_velplanner`) | `/global_waypoints` | `/global_waypoints` | `racecar_version`, `save_csv`, `config_dir` (new) | First output through `unicorn_globalplan` matches the original `vel_planner` on map `f` exactly (vx and ax difference 0.0). **Self-feedback confirmed, see below** |
| `vesc_calibration_node` (`vesc_calibration`) | `odom_topic` (20), `expected_odom_topic` (20), `imu_topic` (50), `joy_topic`; services `~/stop`, `~/reset`, `~/apply`, `~/save` | `cmd_topic`, `~/expected_path` (1), `~/estimated_path` (1), `/pitwall/calib/*`, `/pitwall/events` | As section 6 | Full run in 3.64 s (expected about 3.6); apply to two fake VESC nodes; yaml save; deadman abort; `~/stop`; `~/reset`; `manual_enable`; `save_config` fallback |
| `elrs_joy_node` | Serial `port` | `joy`, `~/debug_channels`, `~/debug_stats` | As section 6 | On a **pseudo-terminal**: settling, axes, launch-file layout, LB and A debounce, RB, stats, failsafe, silence after, survives port loss, missing port exits with an error |
| `keyboard_joy_node` (`keyboard_joy`) | evdev devices | `joy_topic` | `joy_topic`, `keyboard_devices` (new) | Fed from a **FIFO**: 50 Hz, default human, up + left, release, A mode, no device exits with an error |
| `imu_mount_calibration` | `imu_topic` (sensor data) | stdout | `imu_topic`, `duration`, `yaw` | Prints the block and exits 0 |
| `online_vesc_tuner` | `odom_topic` (30), `core_topic` (50), `servo_topic` (50) | `/pitwall/online_calib/*`, `/pitwall/events` | As section 6 | Recovers gains from synthetic data: 3400 and 0.750 |
| `monitor_node` (`pitwall_monitor`) | | `/pitwall/monitor/*` | `watch_cmdline` | RSS, load and CPU of a busy process (100%) |

**Needs a decision: `global_velocity_planner` floods its own topic.** Bug 15 was by reading; it is now measured. One input message makes the node recompute on its own output indefinitely, at **248 to 428 messages/s** of about 778 waypoints on `/global_waypoints` (3 runs). The original's guard has no effect either way. One callback takes about 27 ms in Python, so the original would be limited to roughly 37 messages/s (estimated from that timing; the original was not run under ROS). Rust makes this bug about 10× worse in message rate. I kept it because the rules say bugs stay, and no launch file starts this node. It should not be run alongside the stack until this is decided. The obvious fix is to ignore messages already published by this node.

**Marker topics read as data:** `/state_marker` by `lap_analyser` (latches the pose for its text marker, and enables that marker). No other marker topic is read by a node. `/global_waypoints/overtaking/markers` is RViz-only per a source search and is simplified from one cylinder per point to one line.

**Differences from the originals**
- **`use_sim_time` is not honoured.** r2r needs `rosgraph_msgs` for `/clock`, and it is not in the build filter. The nodes use system time and warn if the parameter is set. No launch file in `stack_master/launch` sets it true.
- **`/parameter_events`:** r2r does not publish these, so `sector_tuner` and `ot_interpolator` publish them on change. Startup events are not sent, and neither is the event for resetting `save_params`.
- **Parameter ranges:** `sector_tuner`'s 0.0 to 2.0 range on `global_limit` and `Sector<i>.scaling` is not enforced by r2r. A `global_limit` above 2.0 is accepted. Scalings are still clipped to `global_limit` and 0.
- **`vesc_calibration_node`:** the five zero commands on Ctrl-C are not sent, because r2r has no shutdown hook. Commands stop with the process, and the mux turns them to zero after 1 s. The sequence runs on a 2 ms timer instead of a thread, so nothing blocks.
- **`keyboard_joy_node`:** uses Linux evdev rather than pynput, so it needs read access to `/dev/input/event*`, and only reads H, A, Q and the arrows and space by key code, regardless of layout. With no readable keyboard it exits with an error rather than publishing with no input.
- **`elrs_joy_node`:** contains the crate's only `unsafe`: a `TCGETS2`/`TCSETS2` ioctl, because no std API sets 420000 baud and `ros/Cargo.toml` was not to change. The serial retry runs on the timer rather than a blocking loop.
- **`lap_analyser`:** a binary has no source directory, so the log goes to `data_dir` (new), else `<share>/lap_analyser/data`, else `./data`. The file name and date are in UTC, not local time. If the log can't be opened, the node continues without it.
- **Pitwall:** publishers are created at startup from a fixed key list rather than lazily, so topics exist from the start.
- **`simple_mux_node`** runs only as UNICORN's flavor. The `creating_autonomous_car` behaviour exists in the library but no node parameter selects it.
- **Errors the original would crash on** are logged at most once per second, and the node keeps running.
- **Not nodes:** the slicers remain library-only, as they need a GUI. `carto_metrics`, `finish_map` and `id_controller` have no executable, as they were not on the requested list.

**Added to the crate:** `pitwall::{find_pids, read_proc, load1}`, `keyboard_joy::parse_evdev_event` (with a test), `VescCalibration::set_current_gains`. Crate tests: 39 pass.

**Added to `ros/src/lib.rs`:** a `tools` module at the end (`Params` with arrays, `Pitwall`, `Throttle`, `delay`, `package_share`, `parameter_event`, `sector_markers`, and others).

**Not exercised**
- **Hardware and real peers:** a real ELRS receiver, real serial timing and 420000 baud (a pseudo-terminal ignores the rate), reconnecting after port loss (only survival was checked), a real keyboard or `/dev/input` permissions, a real IMU, real VESC nodes, real cartographer.
- **The full stack together:** each node was tested alone against a script, so launch files have not been run, and the real sector-tuner-to-OT chain has not run end to end (the OT side saw a scripted event, the sector side's event was observed separately).
- **Specific paths:** `save_csv`, `ot_interpolator`'s `save_params`, `ament`-based config lookup (the tests passed explicit paths), and the `imu_mount` config-file yaw through the node (the library is tested).
- **Long runs:** each test lasted seconds, and the mux's rate was measured over 0.5 s only.

## 8. Fixes

Six flags, all default `false`. With all flags off the crate behaves as before: **no parity test or fixture was edited and all pass** (48 crate tests: 39 before, 9 new in `tests/fixes.rs` and a unit test). Each flag was also run on both settings through the real ROS 2 node in docker (17 checks, 0 failed), and the flags-off node smoke tests were rerun for the changed nodes.

| Flag | Defect in the original | What changed | Test | Measured, off → on | Known risk or limit |
|---|---|---|---|---|---|
| `fix_sector_compounding` | `sector_tuner.py:232` | Scales from an unscaled copy, so nothing compounds | `sector_compounding_scaled_line`, `sector_compounding_overtaking_chain` | Scaled line at scaling 0.9: 0.9, 0.81, 0.729, 0.6561 → 0.9 on every tick. **`/global_waypoints/overtaking` ratio, both real nodes in docker: 0.8105 → 0.9005.** Library chain by start tick: 0.8105, 0.7294, 0.6565, 0.9005 → 0.9005 on all | First-lap speeds rise, because the startup dip is gone. At scaling 1.0 nothing changes. Lap time not measured here; `integration-race` can |
| `fix_velocity_feedback` | `global_velocity_planner.py:129-131` | Skips a message identical in every field to this node's last output | `velocity_feedback_ends_the_loop` | Docker: 308 messages/s → 0, one output per input; output still matches Python. Library: 21 planner calls → 1 | Compares content, as r2r has no `ignore_local_publications`. An identical message from another node is also skipped, which is harmless since the result would be the same. If the input changes, it replans; if another publisher keeps alternating raw and planned lines, it replans each time |
| `fix_calibration_abort` | `vesc_calibration_node.py:423`, `:441` | Deadman abort zeroes speed and steering at once. A NaN setpoint is 0 | `calibration_abort_zeroes_at_once`, `calibration_nan_setpoint_is_zero` | Abort at +0.25 s: zero at +2.76 s → at once. Docker: 2.52 s → within 0.10 s (the test's sampling limit). NaN: +3.0 m/s → 0 | The sequence still runs to its end, about 2.5 s with zero commands, and a new press is ignored until then. Abrupt zero speed is what `~/stop` already did. Motor behaviour on the car not tested |
| `fix_keyboard_space` | `keyboard_joy_node.py:59` | Zero while Space is held; arrows held when it was pressed need pressing again | `space_stops_only_with_the_flag` | Up held, Space: 0.8 → 0, and stays 0 after release until Up is pressed again | **Choice to confirm:** I made Space cancel held arrows, not merely pause them, because resuming on release felt unsafe for a "Stop" key. Works with this node's evdev input, where autorepeat is ignored. Real keyboard not tested |
| `fix_elrs_relink` | `elrs_joy_node.py:486` | Failsafe clears the published RB state. The raw history is kept on purpose | `elrs_relink_passes_the_guards` | RB held through a loss, relink with a 508-count steering jump: RB 1, 0 blocks → RB 0, 10 blocks | The operator must release RB and wait for a clean history (about 10 frames) before pressing again. Bytes and pseudo-terminal only; real receiver not tested. RB low does not by itself leave autodrive in the mux, so this only prevents a phantom engage |
| `fix_lap_accumulators` | `lap_analyser.py:145`, `:228` | First finish-line pass starts the accumulators as later passes do | `lap_one_excludes_what_came_before_it`, `lap_consecutive_wraps_do_not_divide_by_zero` | Lap 1 with 1 m off line before the first pass: average 0.46 → 0.10, max 1.0 → 0.1. Consecutive wraps: `ZeroDivisionError` path → average 0.1 | Lap 1's numbers change, and lap 1 can no longer be compared with logs from the old behaviour. Statistics only; no driving effect |

**How to set them.** Each is a ROS parameter of the same name, read at startup (`-p fix_...:=true`).

| Flag | Rust path |
|---|---|
| `fix_sector_compounding` | `unicorn_tools::sector_tuner::SectorFixes`, through `SectorTuner::with_fixes(params, fixes)`. **This is the one the `race` scenario needs:** `race.rs:1733` calls `SectorTuner::new(sector_params)` |
| `fix_velocity_feedback` | `unicorn_tools::stack_master::global_velocity_planner::VelocityPlanner` field; takes effect in `on_message` |
| `fix_calibration_abort` | `unicorn_tools::stack_master::vesc_calibration::VescCalibParams` field |
| `fix_keyboard_space` | `unicorn_tools::stack_master::keyboard_joy::KeyboardJoyParams`, through `KeyboardJoy::with_params` |
| `fix_elrs_relink` | `unicorn_tools::elrs_joy::ElrsParams` field |
| `fix_lap_accumulators` | `unicorn_tools::lap_analyser::LapAnalyserParams`, through `LapAnalyser::with_params` |

Only `fix_sector_compounding` affects the `race` scenario: it does not use the other five nodes. `SectorFixes`, `KeyboardJoyParams` and `LapAnalyserParams` are separate from the existing constructors because FIXES.md forbids editing parity tests. `SectorParams` is built field by field in `tests/sectors.rs`, so a new field would not compile there, and it is also replaced on every parameter event.

**What these cannot show.** None of this was measured closed loop on a car. `fix_sector_compounding` is the only one that changes racing: the scaled speed is what was configured, but whether first-lap driving is better is for `integration-race` to measure. The overtaking line's speed changes too, and the race report says the state machine reads it only in its fixed-line branch.

**Decided not to fix**
- **`ot_interpolator` only reinterpolates on a parameter event.** This is why the compounded speed stuck, and it also means a later `/global_waypoints` change or an `update_map` does not reach the overtaking line. With the flag on, startup is right, but this limitation remains. It is a separate behaviour and was not asked for.
- **`update_map` handling otherwise:** unchanged.
- **Abort ending the sequence early:** kept to the requested minimum, so the run's remaining sleep still applies.
- **`lap_analyser.py:211`:** a backward jump over 1 m still counts as a lap.
- **Correction to section 5, item 17:** `start_log_cb` not clearing the lists has no visible effect. Both are cleared at the first lap completion, and neither is published before lap 2.
- **`simple_mux`:** left alone, as instructed; `unicorn-safety` handles it.
