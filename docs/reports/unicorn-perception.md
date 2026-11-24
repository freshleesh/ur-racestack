# unicorn-perception

## 1. Ported

| Original | Lines | Rust | Notes |
|---|---|---|---|
| `perception/src/detect.cpp` + `include/detect.h` | 763 + 142 | `src/detect.rs` | clustering, L-shape fit, size filter, obstacle message, params, `saveYaml` |
| `perception/scripts/multi_tracking.py` | 966 | `src/tracking.rs` | `Opponent_state`, `ObstacleSD`, `StaticDynamic`; filterpy `ExtendedKalmanFilter` and `Q_discrete_white_noise` are inlined, because `H = I` |
| `libs/grid_filter/src/grid_filter.cpp` + `include/grid_filter.h` | 119 + 50 | `src/grid_filter.rs` | `GridFilter::load_map_from_yaml` |
| `libs/grid_filter/grid_filter/grid_filter.py` | 75 | `src/grid_filter.rs` | `GridFilter::from_occupancy_grid` |
| `libs/polygon_filter/src/polygon_filter.cpp` + `include/polygon_filter.h` | 117 + 51 | `src/polygon_filter.rs` | same answers without tracing contours (see section 3) |
| `tf2::BufferCore` latest-time lookup (library, not stack code) | - | `src/tf_tree.rs` | needed by the `detect` node, because r2r has no tf2 buffer |
| `libs/frenet_conversion/src/frenet_conversion.cc` | 211 | `src/frenet_cpp.rs` | the converter `detect.cpp` actually uses; not the same as the spline-based one in `unicorn_core` |
| `creating_autonomous_car/perception/perception/{detect,tracking}.py` | 113 + 126 | `src/teaching.rs` | **new code, not a port** (see below) |

`creating_autonomous_car` `detect.py` and `tracking.py` are student skeletons. Each `detect` returns
`[]`, the helpers are TODOs, and `ObstacleTracker.update` is a placeholder that makes a new track per
detection every frame. `src/teaching.rs` implements their docstring steps under the same names and
defaults, and it has no baseline. `detect_ros.py` and `tracking_ros.py` are working ROS wrappers
around them, so they belong to the node layer (section 6).

Two things differ from what the task description assumed:
- `detect.cpp` does not use `polygon_filter`. Nothing in the stack does, apart from its own package
  files. It is ported because it was requested, but it is unused code.
- `detect.cpp` needs the C++ Frenet converter, which was not in `unicorn_core`. Per the porting rules
  it lives in this crate as `CppFrenetConverter`; move it to `unicorn_core` if other crates need it.

## 2. Not ported

- **Debug markers:** `/detect/breakpoints_markers`, `/detect/obstacles_markers_new`,
  `/tracking/static_dynamic_marker_pub` (`publishBreakpoints`, `publishObstaclesMarkers`, `clearmarkers`,
  `publish_Marker`).
- **Debug display and prints:** `cv::imshow` in both filters, `visualizeContours`, and the `debug_mode`
  prints in `multi_tracking.py`.
- **Latency measurement:** `/detect/latency` and `/tracking/latency` are `1 / elapsed` around the tick,
  which belongs in the node. The `/detect/on_track_points` data is ported (`DetectOutput.on_track_points`);
  building the PointCloud2 is left to the node.
- **`pixelToGlobal` in both filters:** it is unused, and it reads an `origin` member that is never set.
- **`polygon_filter`'s `externalContours` and `internalContours` lists:** only the inside/outside answer is kept.
- **`grid_filter_test.py`:** a ROS 1 script with its own publishers, and it is not imported by anything.
- **`saveYaml` / `save_yaml` file layout:** ported, but key order and float text can differ from
  yaml-cpp and PyYAML. Only reloading the file is tested.
- **`pathCb`'s unused arrays and `points` list:** they are never read (section 5, D1). One side effect is
  dropped with them: `GetGlobalPoint` moves `closest_idx_`, which only matters if a later search finds
  nothing. That needs a NaN obstacle centre, and the grid filter rejects NaN points.

Everything else in the listed files is finished.

## 3. Verification

**How the baselines run.**
- `baseline/gen_perception_fixtures.py` compiles the **unmodified** `detect.cpp`, `grid_filter.cpp` and
  `frenet_conversion.cc` with g++ against stub headers (`baseline/cpp_harness/stubs`), and drives them
  through `pathCb`, `laserCb` and `timerCallback` (`baseline/cpp_harness/detect_harness.cpp`). It was not
  too entangled with ROS, so no fixtures had to be written by hand.
- `multi_tracking.py` runs as is, with `rclpy` and the message modules stubbed, and with real filterpy,
  scipy, numpy and transforms3d.
- Inputs come from `unicorn-sim` with its default 0.01 m scan noise, on map `f`. Cars are placed by script
  so that events happen on known ticks.
- The Rust test regenerates the scans and checks an FNV hash against the fixture, so both sides are known
  to use the same bytes. Changing `unicorn-sim` will fail this test until the fixtures are regenerated.

**Results.** `cargo test --release -p unicorn-perception`: 28 tests pass (5 unit, 9 parity, 14 robustness).
The tolerance in every parity test is 1e-9. The errors below are the largest measured, from `--nocapture`.

| Compared | Against | Inputs | Max abs error |
|---|---|---|---|
| Clusters (order, sizes, first/last point, sum), fits, obstacle messages | `detect.cpp` | 6 sim scenarios, 2080 ticks | 1.1e-13 |
| Same | `detect.cpp` | 17 hand-built cases: inf/NaN/zero/negative ranges, tilted and non-unit transforms, zero quaternion, tf failure, hopping clusters, negative `d_max`, size limits, kernels 4 and 7, empty scan | 1.4e-14 |
| `GetFrenetPoint`, `GetGlobalPoint`, `GetClosestIndex`, `GetFrenetOdometry` | `frenet_conversion.cc` | 237 queries, including bad seeds and the seam | 1.1e-14 |
| Both output arrays and per-track state (order, flag, ttl, counts, mean, `x`, diag `P`, `avg_vs`) | `multi_tracking.py` | 13 runs over the sim scenarios, 4560 ticks | 4.3e-14 |
| Same | `multi_tracking.py` | 16 scripted sequences, 1488 ticks | 1.4e-13 |
| `Opponent_state` directly, full `P` | `multi_tracking.py` + filterpy | 60 steps | 2.0e-14 |
| Erosion | real `cv2.erode` | 7 images including even kernels and kernels larger than the image, plus `f.png` at kernels 1, 3, 7 | exact |
| Python `GridFilter` | `grid_filter.py` | 207 points, 5 kernels | exact |
| `TfTree::lookup_latest` | real `tf2_ros.Buffer` (Jazzy), via `baseline/gen_tf_fixtures.py` in docker | 536 lookups in 4 op sequences: 274 found, 262 failing on both sides | 4.0e-15 |
| Grey PNG/RGB/RGBA/16-bit load | real `cv2.imread` | 4 files | exact |
| `PolygonFilter` | real `findContours` + `pointPolygonTest`, following the steps of `polygon_filter.cpp` | 7168 pixels, 18 images at 2 kernels: nested components, 8-connected lines, single pixels, all-free | exact |

Scenarios: `static_appear_remove`, `static_passed`, `moving_across_seam`, `occluded_by_parked_car`,
`stop_vanish_reappear`, `two_close_cars`. Tracker variants: default, `noMemoryMode=false`,
`publish_static=false`, `ttl_static=40`, `var_pub=1e-5`, and detection at half the tracker's rate.
What the original does on them, measured from the fixtures:
- **Moving car across the seam:** one id throughout, and mean published `vs` of 2.204 m/s against a true 2.2.
- **Occlusion:** in `occluded_by_parked_car` the weaving car got four different ids (2, 3, 4, 5), because a
  track is dropped after 4 ticks without a match (bug T3). I did not separate which gaps come from the parked
  car and which from the car nearing the track edge, where the eroded map hides it.
- **Stopping:** the track returns to static through `vs_reset`.

**Unverified. Please read this list.**
- **The fixtures used no real rclcpp, rosbag or real LiDAR.** The stub's tf2 point transform was later
  compared with the real Jazzy tf2 headers on 5 transforms, including tilted and non-unit quaternions, and
  was bit-identical. Section 7 covers what ran on real ROS.
- **OpenCV C++ is not installed.** The stub's `imread` returns bytes from real `cv2`, and its `erode` was
  compared with `cv2.erode` only on `f.png` with kernel 7 (asserted by the generator). `cv2` here is 5.0.0;
  the version on the car was not checked. The truncating colour-to-grey rule was fitted to `cv2` 5.0.0 on
  the fixture PNGs. Both shipped maps are single-channel, so this path is not used by them.
- **Python's messages are dataclass stubs**, not rosidl classes. `list.remove` still compares by value.
- **All C++ results are x86-64 with g++ 13.** Casting NaN or infinity to `int` is undefined behaviour in
  `grid_filter.cpp`, and the fixtures record the x86-64 outcome. The car's architecture is untested (D3).
- **The simulator is itself a limit on realism.** `Simulator::step` overlays other cars using ranges from
  the car centre, while the walls use the laser position 0.27 m ahead, so the second car appears slightly
  displaced in the scan.
- **Hand-tested only, with no baseline:** `src/teaching.rs`, `dyn_param_cb` on both nodes, `save_yaml` on
  both nodes, `measure` on-track points. The tracker's `dyn_param_cb` has no test at all; it only copies fields.
- **Where the original raises or has undefined behaviour,** the Rust behaviour is my choice and is only
  checked not to panic (`tests/robustness.rs`). See section 5.
- **`cargo clippy -p unicorn-perception --all-targets`** reports nothing in this crate, and `cargo fmt` is
  applied. Clippy still reports 5 warnings in the dependencies `unicorn-core` and `unicorn-sim`, which I left alone.

## 4. Measured improvements

Run on an AMD Ryzen 9 7950X, pinned with `taskset -c 23`, 5 runs per row (3 for the marker and -O0 rows).
Ranges are across runs. **Load average was 33-38 on 32 threads during measurement**, because other builds
were running, so p99 and max carry noise; compare means first.

Detection, one tick over all 6 scenarios (2080 ticks, repeated 20 times, identical bytes). Covers clustering,
fit, size filter and obstacle message on both sides. The harness stubs make tf lookup, clock and publish
trivially cheap on the C++ side, and the Rust side has none of them.

| Build | mean (µs) | p50 (µs) | p99 (µs) | clustering mean (µs) | fit mean (µs) |
|---|---|---|---|---|---|
| C++ `-O3` (colcon `Release`, what the stack's README builds; no `-DNDEBUG` here; `detect.cpp` has no asserts) | 41.7-43.2 | 31.4-32.9 | 235-238 | 13.1-13.7 | 28.0-29.0 |
| C++ `-O2` | 45.0-45.4 | 33.2-33.5 | 263 | 13.1-13.3 | 31.4-31.7 |
| C++ `-O0` (for reference only) | 364-368 | 306-311 | 1495-1511 | 113-115 | 229-231 |
| Rust release | **15.0-15.1** | **11.8-11.9** | **77** | **4.5** | **10.0** |

Rust is about 2.8 times faster than the `-O3` C++ on mean tick time. The likely reasons are reused buffers
instead of eight `std::vector` allocations per candidate angle per cluster, and a cached beam cos/sin
table. I did not measure how much each contributes. Allocation counts were not measured either, so "no
per-tick allocation" is a design intent rather than a measured result.

Tracker, one tick of predict + update + publish (2080 ticks; Rust repeated 20 times, Python 2 times; the
same C++ detections and the same scans):

| | mean | p50 | p99 |
|---|---|---|---|
| `multi_tracking.py` | 59.1-60.7 µs | 36.8-38.2 µs | 168-174 µs |
| `multi_tracking.py` including `publish_Marker` | 81.7-83.4 µs | 59.4-67.9 µs | 215-224 µs |
| Rust release | **376-382 ns** | **301-311 ns** | **932-951 ns** |

Rust is about 158 times faster on mean tick time against Python without markers. Python's real cost is
probably higher: its messages here are plain dataclasses, not rosidl classes, and publishing does nothing.

Peak RSS of the whole tracker bench process: Python 128 MB, Rust 36 MB. Both load the same JSON fixtures
and scan file, so this is not a node footprint.

Neither original is close to its 25 ms budget at 40 Hz on this machine, so these gains do not change whether
a deadline is met here. Their value would be on slower car hardware, which I did not measure, and in spare CPU.

Reproduce:
```
baseline/.env/bin/python baseline/gen_perception_fixtures.py
CARGO_TARGET_DIR=target/unicorn-perception cargo build --release -p unicorn-perception --example bench_perception
R=target/unicorn-perception/release/examples/bench_perception
taskset -c 23 $R detect 20
taskset -c 23 $R tracker 20
taskset -c 23 baseline/.env/bin/python baseline/bench_perception.py tracker 2
taskset -c 23 baseline/.env/bin/python baseline/bench_perception.py tracker_markers 2
mkdir -p /tmp/b && baseline/.env/bin/python baseline/bench_perception.py detect_case /tmp/b/all.case /tmp/b/f.gray
CV_STUB_GRAY=/tmp/b/f.gray taskset -c 23 target/unicorn-perception/harness/detect_harness /tmp/b/all.case /tmp/b/o.json 20; cat /tmp/b/o.json
```
The harness that the generator builds is `-O2`. For `-O3`, rebuild it with the same g++ line as `build_inputs()`.

## 5. Bugs found in the original

All are preserved unless marked **fixed**. Every fix is limited to a case where the original crashes or has
undefined behaviour. Paths are relative to `unicorn-racing-stack/`.

**Detection**
- **D1 `perception/src/detect.cpp:47-48,126-135`: two parameters do nothing.** `boundaries_inflation` only
  feeds arrays and a local `points` list that are never read, and `max_viewing_distance` is never read.
  Tuning them has no effect on detection.
- **D2 `detect.cpp:282,286,640`: stamp and transform do not match the scan.** The stamp is the clock time, not
  the scan's, and the transform is the latest available (`TimePointZero`). A scan taken earlier is projected
  with a newer pose. The timer also reprocesses the same scan if no new one came. Moved to the node layer
  unchanged (section 6). Not measured.
- **D3 `race_utils/f110_utils/libs/grid_filter/src/grid_filter.cpp:99-100`: undefined cast.**
  `static_cast<int>` of NaN or infinity, and `LaserScan` commonly has inf ranges. On x86-64 this gives
  `INT_MIN`, which the bounds check rejects. On ARM a NaN would convert to 0, so it would index pixel 0 (not
  tested here). **Fixed:** Rust always rejects, which matches x86-64.
- **D4 `grid_filter.cpp:99-100`, `grid_filter.py:65-66`: truncation toward zero.** A point up to one cell
  outside the low edge maps to pixel 0, for example x = -0.05 at 0.1 m resolution.
- **D5 `grid_filter.cpp:36-38`: dead check.** `cv::flip` runs before `image.empty()`, so a missing map throws
  instead of reaching the error return. **Fixed:** returns `Err`.
- **D6 `grid_filter.cpp:93-116` vs `grid_filter.py:49`: different free-space rules.** C++ needs grey exactly
  255; Python treats anything other than 100 as free, including unknown (-1). `maps/f/f.pgm` uses 254 for free
  space, so C++ would see no free cells if given that file. `detect.cpp:64` always loads the `.png`, whose free
  value is 255, so this does not fire today.
- **D7 `grid_filter/grid_filter/grid_filter.py:61`: no guard on kernel size.** `set_erosion_kernel_size(0)`
  raises in `cv2` (checked on 5.0.0). The C++ guards it. **Fixed:** clamped to 1 as in C++.
- **D8 `detect.cpp:42,321`: `lambda_deg` default of 0 makes `d_max` negative** (`sin(l - d_phi)` is negative),
  so no point joins the previous cluster on the first test. The shipped yaml sets 10, so this needs a missing
  parameter. Covered by a fixture.
- **D9 `detect.cpp:645`: uninitialised `int idx_i`,** read by `frenet_conversion.cc:146`. It is harmless with
  `full_search = true` because the computed start is unused. Rust passes 0. `detect.h:122` also declares
  `laserPointOnTrack`, which has no definition, and `normalizeS` and `car_s_` are unused.
- **D10 `race_utils/f110_utils/libs/frenet_conversion/src/frenet_conversion.cc:17-22`: too-short paths.** An
  empty path is undefined behaviour, and a single waypoint leaves an empty array that `.at()` then throws on.
  **Fixed:** `Err`, keeping the previous path.
- **D11 `frenet_conversion.cc:115`: `fmod` keeps the sign,** so `s_center` can be negative near the seam while
  `s_start` and `s_end` are wrapped (`detect.cpp:654-655`). It did not occur in the 2080 sim ticks. The tracker
  tolerates it (scripted case `laps_and_negative_s`).
- **D12 `race_utils/f110_utils/libs/polygon_filter/src/polygon_filter.cpp:27`: filter ignores map geometry.**
  A local `double resolution` shadows the member and `origin` is never set, so `isPointInside` treats world
  coordinates as pixels. `debug(true)` in the constructor also blocks on `cv::waitKey(0)`. The library has no
  users. The geometry bug is kept; the blocking display is dropped.

**Tracking** (`perception/scripts/multi_tracking.py`)
- **T1 `:129,:732-733`: `predict`'s target-velocity branch is dead code.** `useTargetVel` becomes true only
  just before the track is removed, so `P_vs` and `ratio_to_glob_path` have no effect. That branch was only
  checked by calling `Opponent_state` directly.
- **T2 `:119`: wrong waypoint index in that dead branch.** It wraps by track length in metres rather than by
  waypoint count, so on a 0.1 m raceline it can only read the first 10% of waypoints, and it would raise
  `IndexError` on waypoints spaced over 1 m. **Fixed for the crash only:** out of range means no speed term.
- **T3 `:755-756`: `ttl_dynamic` is mostly ineffective.** A moving track loses `ttl` as set from `ttl_static`
  (3), so it is removed after 4 missed ticks regardless of `ttl_dynamic` (40). Measured with `dropout_default`:
  measurements stop at tick 40 and the track is gone after tick 42. An occluded opponent therefore loses its
  id after about 0.1 s and gets a new one when seen again.
- **T4 `:888-921`: invalid position published.** A moving, initialised track whose `P[0][0]` is at or above
  `var_pub` keeps the message defaults `s_center = 0, d_center = 0`, and is published that way on
  `/tracking/raw_obstacles`. Measured with `var_pub_tiny`: it reports x = 1.755, y = -3.700, the start line,
  while the real track is near s = 33.
- **T5 `:876,:904-906`: wrong static flag.** A moving track without an initialised filter is published with
  `is_static = True`.
- **T6 `:903,:919-921`: duplicate output.** A published dynamic obstacle goes into both `/tracking/obstacles`
  and `/tracking/raw_obstacles`. It looks deliberate; recorded so consumers know.
- **T7 `:176-179`: the filter shift duplicates the newest value.** `a[0] = v; a[1:] = a[:-1]` leaves `v` in
  the first two slots, so the reported `vs` and `vd` weight it double and hold only four distinct values.
- **T8 `:167,:183`: `vs_list` is appended twice per update,** and `avg_vs` is computed between the two
  appends. The reset test at `:708` therefore has an uneven window.
- **T9 `:666-672`: field-of-view beam index is off by 1 degree (4 beams).** `removed_deg` works out to 1 for
  1080 beams, while the scan index for an angle measured from the first beam is `4 * angle`. It also assumes
  exactly 4 beams per degree, whatever the scan's real `angle_increment`.
- **T10 `:661-672,:684`: crashes in the field-of-view check.** Before the first scan `len(None)` raises; the car
  exactly on the obstacle gives `int(round(nan))`; a scan of one beam gives `min([])`. None of this is inside the
  `try` at `:744`. **Fixed:** returns `false`. Reached only with `noMemoryMode: false`.
- **T11 `:493`: stale measurements are reused.** With no new detection the timer re-applies the last message as
  if it were new. The half-rate run still gave a mean `vs` of 2.207 (2.204 at full rate), so it did not hurt
  there. The stale case with a stopped detector is covered by `stale_message_reprocessed`.
- **T12 `:393-404`: a missing required parameter** becomes `None` and fails later in arithmetic. **Fixed:**
  `TrackerParams::from_yaml` returns `Err` at start-up.
- **T13 `:455-482`: `save_yaml` drops `measure` and `from_bag`** from the file. `dyn_param_cb` (`:415-427`) also
  never refreshes `max_dist` or `var_pub`, although `save_yaml` writes them.
- **T14 `:157`: singular `S` raises `LinAlgError`.** This is only reachable with all-zero measurement variances.
  **Fixed:** the correction is skipped.

## 6. Follow-ups for the ROS 2 node layer

**`detect` (wraps `Detect`).** Timer at `rate_detect` (yaml 40 Hz) calls `timer_callback(transform)`.
- Subscribes: `/scan` `LaserScan` (`SensorDataQoS`) to `laser_cb`; `/global_waypoints_scaled` `WpntArray`
  (depth 10) to `path_cb`; `/car_state/odom_frenet` `Odometry` (depth 10), which is a no-op and can be dropped.
- Publishes (depth 5): `/detect/raw_obstacles` `ObstacleArray`, frame `map`, stamp = clock now. With `measure`:
  `/detect/latency` `Float32` (1 / seconds, around clustering through `checkObstacles`), and
  `/detect/on_track_points` `PointCloud2` from `on_track_points`.
- Debug markers if wanted: `/detect/breakpoints_markers`, `/detect/obstacles_markers_new`.
- Transform: look up `map -> laser` with `tf2::TimePointZero` and a 1 s timeout, and pass `None` on failure,
  which publishes an empty list. That 1 s block happens inside a 40 Hz timer in the original.
- Scan: widen `f32` fields to `f64` in `LaserScan`, as `double r = msg->ranges[i]` does.
- Parameters, from the `detect:` block of `opponent_tracker_params.yaml`: as in `DetectParams`, plus `map`
  (default `default_map`) and `save_yaml_path`. Numbers may be int or double.
- Map: `<stack_master share>/maps/<map>/<map>.{yaml,png}` into `GridFilter::load_map_from_yaml`.
- Dynamic parameters: forward to `dyn_param_cb`, unless `from_bag`. Call `save_yaml` when `save_params` is set.

**`tracking` (wraps `StaticDynamic`).** Create a timer at `rate_tracking` (yaml 40 Hz) once `path_callback`
has first returned `Ok`; it calls `timer_callback`, and `None` means publish nothing.
- Subscribes (depth 10): `/detect/raw_obstacles` to `obstacle_callback` (stamp in seconds);
  `/global_waypoints_scaled` to `path_callback`; `/car_state/odom_frenet` to `car_state_callback(pose.position.x)`;
  `/car_state/odom` to `car_state_glob_callback(x, y, yaw_from_quaternion(w, x, y, z))`.
- Subscribes (`qos_profile_sensor_data`): `/scan` to `scans_callback`.
- Publishes (depth 5): `/tracking/obstacles` from `output.obstacles`, and `/tracking/raw_obstacles` from
  `output.raw_obstacles`, both frame `map` with the latest detection stamp; marker topic
  `/tracking/static_dynamic_marker_pub` if wanted. With `measure`: `/tracking/latency` `Float32` (depth 10),
  1 / seconds around predict + update only.
- Parameters: the `tracking:` block, into `TrackerParams::from_yaml`, plus `save_yaml_path`. Node name `tracking`,
  with `allow_undeclared_parameters` and `automatically_declare_parameters_from_overrides`.
- Dynamic parameters: unless `from_bag`, on parameter events for `/tracking`, call `dyn_param_cb` with `DynParams`.
  If `save_params` is true, call `save_yaml` and reset it to false.

**`GridFilter` for the planners.** The Python class subscribes to the map topic with `TRANSIENT_LOCAL`, depth 1,
`KEEP_LAST`, and uses only the first map. Build with `from_occupancy_grid` once.

**Teaching nodes (`creating_autonomous_car`), using `src/teaching.rs`.**
- `detect_ros.py`: `/scan` (depth 10) to `/detections` and `/detection_markers`; params `detector_type`,
  `cluster_threshold`, `min_points`, `max_range`, `min_range`, `dbscan_eps`, `publish_markers`.
  Message size is `max(width, height, 0.05)`.
- `tracking_ros.py`: `/detections` to `/tracked_obstacles` and `/tracking_markers`; params `max_coasting`,
  `association_threshold`, `min_hits`, `publish_markers`. `dt` comes from the clock, 0.05 on the first call and
  at least 1e-3. It maps `x_m`, `y_m` to `cx`, `cy` and `vx`, `vy` to `vs`, `vd`, and sets `is_static` when
  `hypot(vx, vy) < 0.1`.

**For later moves into `unicorn_core`:** `CppFrenetConverter` (`src/frenet_cpp.rs`) and `Transform`
(`src/detect.rs`), if other crates need them.

## 7. ROS 2 nodes

| Executable | Node | Source | Binary |
|---|---|---|---|
| `detect` | `detect` | `perception/src/detect.cpp` | `ros/src/bin/detect.rs` |
| `tracking_node` | `tracking` | `perception/scripts/multi_tracking.py` | `ros/src/bin/tracking_node.rs` |

Names match `stack_master/launch/race.launch.xml`, including its `-r /tracking/obstacles:=...` remap.

**`detect` topics.** Timer: wall timer at `rate_detect`.

| Topic | Direction | Type | QoS |
|---|---|---|---|
| `/scan` | in | `LaserScan` | sensor data (best effort, depth 5) |
| `/global_waypoints_scaled` | in | `WpntArray` | reliable, volatile, depth 10 |
| `/car_state/odom_frenet` | in, ignored as in the original | `Odometry` | reliable, volatile, depth 10 |
| `/tf` | in | `TFMessage` | reliable, volatile, depth 100 (`DynamicListenerQoS`) |
| `/tf_static` | in | `TFMessage` | reliable, transient-local, depth 100 (`StaticListenerQoS`) |
| `/detect/raw_obstacles` | out | `ObstacleArray` | reliable, volatile, depth 5 |
| `/detect/breakpoints_markers`, `/detect/obstacles_markers_new` | out | `MarkerArray` | depth 5; skipped with `markers:=false` |
| `/detect/latency`, `/detect/on_track_points` | out, with `measure` | `Float32`, `PointCloud2` | depth 5 |

**`tracking_node` topics.** Timer: wall timer at `rate_tracking`.

| Topic | Direction | Type | QoS |
|---|---|---|---|
| `/detect/raw_obstacles` | in | `ObstacleArray` | reliable, volatile, depth 10 |
| `/global_waypoints_scaled` | in | `WpntArray` | reliable, volatile, depth 10 |
| `/car_state/odom_frenet`, `/car_state/odom` | in | `Odometry` | reliable, volatile, depth 10 |
| `/scan` | in | `LaserScan` | sensor data |
| `/tracking/obstacles`, `/tracking/raw_obstacles` | out | `ObstacleArray` | reliable, volatile, depth 5 |
| `/tracking/static_dynamic_marker_pub` | out | `MarkerArray` | depth 5; skipped with `markers:=false` |
| `/tracking/latency` | out, with `measure` | `Float32` | depth 10 |

**Parameters.** Both blocks of `opponent_tracker_params.yaml`, same names, through `--params-file`.
- `detect` also reads `map` and `save_yaml_path`.
- `tracking_node` also reads `save_yaml_path`.
- `markers` (default true) is new, as `docs/NODES.md` asks.
- `stack_master` is found through `AMENT_PREFIX_PATH`, the same index `get_package_share_directory` uses.

No marker topic is read as data by any node: a search of `unicorn-racing-stack` found these topics only in
their own sources and RViz configs.

**How the transform differs from `lookupTransform("map", "laser", TimePointZero, 1 s)`.** `TfTree` copies tf2's
meaning of `TimePointZero`: latest common time over the path, static edges ignored, interpolation and slerp, 10 s
history, and the same failure when an edge has no data at that time. It matched the real Jazzy buffer on all 536
lookups in the fixtures. Fixture runs also corrected two of my assumptions about tf2: a repeated stamp replaces
the sample, and a sample of the other kind (static or dynamic) replaces the frame's cache.

The remaining differences:
- **No 1 s wait.** The original blocks its timer up to 1 s when the transform is missing, so it publishes about
  once a second, and stalls its other callbacks while it waits. This node fails the lookup at once and keeps
  publishing empty obstacle lists at the timer rate. This is the one visible output change.
- **Failure log rate.** The original logs on each failed lookup, which is about 1 Hz because of the wait. This node
  logs once per `rate_detect` ticks, which is also about 1 Hz.
- **Threading.** tf2's listener runs on its own thread. Here `/tf` is handled on the node's single thread, drained
  every 1 ms or so, so a transform that arrives during a tick is only used on the next tick. r2r's subscription
  channel holds 10 messages and could drop `/tf` if a tick stalled the thread for longer than that takes to fill.
- **Time jumps.** tf2's buffer clears itself on a backward clock jump. `TfTree` does not, so after a clock reset old
  samples stay newest until the new stamps pass them.
- **`QUATERNION_TOLERANCE`** (10e-3) is from my memory of tf2's source. No fixture covers a denormalized quaternion.

**Other differences from the originals.**
- `use_sim_time` is not honoured: stamps come from `Clock::create(ClockType::RosTime)`, as in `controller_manager`,
  with no sim time source attached. The launch files I checked set it to false.
- `tracking_node`'s timer ticks from start-up and does nothing until ready, rather than being created at the first path.
- `/detect/latency` covers the whole `timer_callback` including the Frenet conversion. The original stops before
  that conversion. It also uses a monotonic clock instead of the ROS clock.
- A second `save_params: true` on `detect` without a change in between does not save again, because r2r only reports
  changed values. The original would save each time.
- With `from_bag`, parameter services still exist and accept values, with no effect on the algorithm.
- A bad configuration exits with an error at start-up (missing `stack_master`, missing map, missing tracking parameter).

**Smoke test** (docker, `ROS_DOMAIN_ID=11`, Cyclone DDS). Both nodes ran together with the real params file and `f` map,
through a temporary `AMENT_PREFIX_PATH` prefix, because `stack_master` is not installed in the image. Confirmed:
- **Parity through real ROS:** 100 ticks of `moving_across_seam` went through `/scan` and a real `/tf` chain
  (`map -> odom -> base_link`, plus `/tf_static` `base_link -> laser`). `/detect/raw_obstacles` matched the C++ golden on
  all 100 ticks, with a max error of 2.8e-14.
- **Tracker output:** `/tracking/obstacles` carried one dynamic track with a stable id. Inputs were paced at about 12 Hz
  rather than 40, and the tracker assumes its own rate, so its `vs` (about 0.67) is scaled down from the true 2.2 by that
  ratio. This shows the pipeline works; it is not a speed parity check.
- **Rate and QoS:** `/detect/raw_obstacles` measured 40.000 Hz. `ros2 topic info -v` showed the QoS in the tables above for
  every topic checked (`/detect/raw_obstacles`, `/tracking/obstacles`, `/scan`, `/global_waypoints_scaled`, `/tf`, `/tf_static`).
- **Remap:** `-r /tracking/obstacles:=/tracking/obstacles_raw` works.
- **Parameters:** `ros2 param set /detect min_size_n 2000` empties the obstacles; `ros2 param set /tracking ttl_static 7`
  reaches the tracker (it appears in the saved file); `save_params` writes both blocks, and resets to false on `tracking`.
- **Bad input leaves both nodes running:** empty path (logged once), NaN and inf scan, and `/tf` entries with a self-parent
  or a bad quaternion (logged and rejected).
- **Missing transform:** empty lists published and a throttled error (11 lines in about 8 s). No log noise before a scan
  and path arrive (0 lines).
- **`measure:=true`:** `/detect/latency`, `/tracking/latency`, and `/detect/on_track_points` with `point_step` 16 (width 0,
  because no transform was given in that run). `markers:=false`: no marker messages on the tracking topic.
- **Bad start-up:** missing `stack_master`, missing map and missing parameters exit with status 1 and a message.

**Not exercised.**
- The full `race.launch.xml`, a real car, or real `/tf` publishers from the stack (`particle_filter`, `cartographer`,
  `vesc_to_odom`). The peers here were my script.
- `/detect/on_track_points` with non-empty data.
- Marker contents in RViz. I saw one `/tracking/static_dynamic_marker_pub` message by `ros2 topic echo`; the DELETE path and
  the `/detect/*` marker topics were not inspected.
- `from_bag: true`, a tracker `save_yaml` to a custom `save_yaml_path` (read only at start-up, as in the original),
  sim time, and clock jumps.
- `tracking_node` parity beyond the above: the tracker's algorithm parity comes from the crate tests in section 3, not
  from this run, because its timer is not in step with inputs over ROS.
- Clippy on the node binaries; `rustfmt` was applied to them, and they compile in docker.

The smoke scripts were throwaway and are deleted, as `docs/NODES.md` allows.

## 8. Fixes

All flags default to `false`, in `unicorn_perception::tracking::TrackerParams`, and are read by `TrackerParams::from_block`
and `from_yaml`. In the node they are ROS parameters of the same name, read at start-up: `-p fix_ttl_dynamic:=true`, or the
`tracking:` block of the params file. With all flags off, the 28 earlier tests pass with no parity test or fixture edited.
`save_yaml` writes a flag only when it is on. Tests are in `tests/fixes.rs`.

To reproduce: `cargo test --release -p unicorn-perception --test fixes -- --nocapture --test-threads=1`. Inputs on both
settings are identical: `unicorn-sim` scans through `Detect` and `StaticDynamic` at 40 Hz in lock-step, with shipped parameters.

| Flag | Defect | What changed | Test | Before → after | Known risk |
|---|---|---|---|---|---|
| `fix_ttl_dynamic` | T3, `multi_tracking.py:755-756` (ttl set at `:614`) | On a match, a moving track's `ttl` restarts from `ttl_dynamic` instead of `ttl_static` | `ttl_dynamic_keeps_the_id_through_a_short_gap_and_flag_off_does_not`, `ttl_dynamic_limits_how_long_a_removed_car_lingers` | Gap that keeps the id: a 4-tick gap loses it → a 38-tick gap (0.95 s) keeps it, 45 ticks does not. Removed car stays published: 3 ticks (0.075 s) → 40 ticks (1.000 s) | Ghost opponent (below) |
| `fix_invalid_position` | T4, `multi_tracking.py:888-921` | A moving track over `var_pub` reports its last measurement on `/tracking/raw_obstacles`, not s=0, d=0 | `invalid_position_reports_the_measurement_instead_of_the_start_line` | With `var_pub=1e-9`: s=0, d=0 → s=34.95, d=0.1. With shipped parameters: 0 messages change | No effect at shipped `var_pub`, and no node reads that topic |
| `fix_static_flag` | T5, `multi_tracking.py:876` | A moving track not published as an estimate has `is_static=false` | `static_flag_marks_a_moving_track_without_a_filter_as_moving` | After a speed-gate trip: true → false. With shipped parameters: 5 of 2637 raw messages change | Same topic: no node reads it |

**Choice in `fix_invalid_position`.** The task allowed either dropping the message or correcting it. I report the last
measurement, because that is what the same branch already does for a moving track without a filter (`:905`), and the track still
exists. It stays off `/tracking/obstacles`.

**`/tracking/raw_obstacles` has no reader.** In `unicorn-racing-stack`, only `multi_tracking.py` mentions it, and in this repo
only the tracker and its node; `race.rs` passes `out.obstacles` to the merger. So T4 and T5 correct a wrong message but cannot
change racing. In the 2637 raw messages of the sim scenarios, the largest `P[0][0]` was 0.028 against `var_pub = 1.0`, so T4
did not fire on shipped parameters, even with `fix_ttl_dynamic` on.

### `fix_ttl_dynamic` measurements

**The recorded failure.** A car 4 m ahead of ego at 2 m/s disappears from the scans for a gap, then continues on its path:

| Gap (ticks at 40 Hz) | Id kept, off | Id kept, on | Published during the gap, off | Published during the gap, on |
|---:|:---:|:---:|---:|---:|
| 4, 6, 8, 12, 20, 30, 38 | no | yes | 3 | the whole gap |
| 45, 60, 80 | no | no | 3 | 40 |

**Lingering after real removal.** The same car, removed at tick 120 and never returning:

| | Published | Moving on `/tracking/obstacles` | Furthest coasted from its last true position |
|---|---:|---:|---:|
| off | 3 ticks (0.075 s) | 3 ticks | 0.39 m |
| on | 40 ticks (1.000 s) | 39 ticks | 2.36 m |

So the lingering is about 13 times longer. Its length is bounded by `ttl_dynamic` (40). The published `is_visible` stays true
during the coast (`:896`), so a consumer can't tell a ghost from a seen car. The last of the 40 ticks is a raw message, because the filter
expires a tick before the track. The node smoke test agrees: last moving message 0.075 s after measurements stop with the flag off
(3 messages), 0.958 s with it on (39 messages).

**The worst case I found: a car stops while out of sight.** The prediction runs ahead at the old speed, misses the 1 m gate, and the
car gets a new track while the ghost lives on. In this scenario the flag makes things worse, with no gain:

| Gap (ticks) | Id kept, off / on | Ticks with more moving messages than cars, off → on | False moving messages, off → on |
|---:|:---:|---:|---:|
| 20 | no / no | 3 → 20 | 3 → 39 |
| 30 | no / no | 3 → 30 | 3 → 39 |
| 45 | no / no | 3 → 39 | 3 → 39 |

**The six crate scenarios.** Same definitions as integration-race. Rows not shown (`static_appear_remove`, `static_passed`,
`stop_vanish_reappear`, `two_close_cars`) did not change on any column. False moving messages and excess-moving ticks are 0 on both
settings in every row.

| Scenario | Id switches, off → on | Continuous, off → on | Coverage, off → on | Max `P[0][0]`, off → on |
|---|---:|---:|---:|---:|
| `occluded_by_parked_car` | 3 → 1 | 2 → 1 | 0.834 → 0.997 | 0.0020 → 0.0270 |
| `moving_across_seam` | 0 → 0 | 0 → 0 | 0.630 → 0.720 | 0.0020 → 0.0282 |

The higher coverage in `moving_across_seam` comes from coasting over a real absence of data, not from new detections.

**What this cannot tell you.**
- **The race id switches of 2 to 13 per run are not measured here.** `docs/reports/unicorn-stack-race.md` counts mostly
  re-acquisitions: its "continuous" column, with the previous association at most 0.5 s earlier, is 0 to 2.3. This flag helps gaps under about
  1 s, so gaps of 0.5 to 1 s should improve too, and gaps over 1 s can't. How many fall in that range is only known from the race scenario.
- **Whether fewer id switches make racing better is unknown.** A planner or state machine may keep avoiding a ghost for up to 1 s.
  That trade-off needs closed-loop measurement by integration-race, and I would judge it on `planner` behaviour and false
  `TRAILING`/`OVERTAKE` entries as well as on id switches.
- `ttl_dynamic` is the tuning knob. By construction the coast length follows it, so a value around 20 should give about 0.5 s of each, but I did
  not run that value.
- All gaps here are removal of the car from the scan, plus the one weaving scenario. Real LiDAR occlusion was not tested.

### Not fixed

**T7 (`:176-179`) and T8 (`:167,:183`): left alone.** Neither is clearly a defect with a failing input.
- **T7** reads like a slip: the shift runs after the assignment, so the newest value is counted twice in a 4-value window. But the result
  is a working low-pass filter. I computed both forms from the same runs, without a flag:

  | Scenario | Published (as is): mean, std | True 5-sample window: mean, std | Max difference |
  |---|---:|---:|---:|
  | `moving_across_seam` (truth 2.2 m/s) | 2.233, 0.097 | 2.231, 0.102 | 0.235 m/s |
  | `stop_vanish_reappear` | 1.603, 0.571 | 1.613, 0.560 | 0.113 m/s |

  The correct-looking form is no better on noise: slightly worse in the first row, and the second row mixes a stop into its spread. Changing it would alter the
  published `vs` that downstream tuning has seen, for no measured gain.
- **T8** double-appends to `vs_list`. It only makes the `avg_vs` window change length, and every sample is counted equally, so the
  mean of a steady speed is the same. I did not measure its effect on when `vs_reset` fires; I read the code and found no failing input.
  Reclassification worked in `stop_vanish_reappear`: the car stops at tick 120 and the track goes static at tick 144.

**Other recorded bugs** were not in this task and stay as they were, including T9, the 1° field-of-view offset.

Clippy and fmt are clean on this crate. The node binary builds; the smoke test above ran with all three flags on and off, on `ROS_DOMAIN_ID=11`.
