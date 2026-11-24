# unicorn-virtual

Simulator bridge logic and virtual perception nodes, without ROS. Each node is a struct: subscriptions
are methods and timer bodies return what the node publishes.

## 1. Ported

| Original | Lines | Rust module |
|---|---:|---|
| `f1tenth_gym_ros/gym_bridge.py` | 984 | `bridge.rs`; OpenCV drawing in `draw.rs` |
| `f1tenth_gym_ros/collision_detector.py` | 128 | `collision_detector.rs` |
| `f1tenth_gym_ros/obstacle_publisher.py` | 352 | `obstacle_publisher.rs` |
| `virtual_perception/opponent_controller.py` | 355 | `opponent_controller.rs`, `follow_the_gap.rs` |
| `virtual_perception/opponent_vehicle.py` | 409 | `opponent_vehicle.rs` |
| `virtual_perception/scan_overlay.py` | 202 | `scan_overlay.rs` |
| `virtual_perception/static_obstacle_manager.py` | 104 | `static_obstacle_manager.rs::StaticObstacleManager` |
| `virtual_perception/tracking_merger.py` | 147 | `tracking_merger.rs` |
| `creating_autonomous_car/simulator/obstacle_publisher/.../dynamic_obstacle_publisher.py` | 345 | `dynamic_obstacle_publisher.rs` |
| `creating_autonomous_car/simulator/obstacle_publisher/.../static_obstacle_manager.py` | 221 | `static_obstacle_manager.rs::CacStaticObstacleManager` |

The bridge drives `unicorn_sim::Simulator` and scans with `unicorn_pf::RaycastEngine`.

Not in `unicorn_core`, added to this crate: `msgs.rs` (`StateMarker`, `MarkerAction`) and `util.rs`
(`py_floordiv`, `np_interp`, `abs_argmin`). They could move to `unicorn_core`.

## 2. Not ported

- **ROS plumbing:** publishers, subscribers, TF broadcasts, QoS, executors, parameter declaration.
  Section 6 lists them. Message stamps, frame ids and the wheel TFs are built by the node layer from
  `BridgeTick` and `OpponentTick`.
- **Debug markers:** `/collision_marker`, `/dummy_obstacle_markers`, `/vil/opponents_viz`,
  `/dynamic_obstacle_marker`, `/static_obstacle_markers`. `CollisionTick.clear_marker` tells the node when
  the collision text is cleared.
- **CAC clear button:** the RViz interactive marker of `static_obstacle_manager.py`. `clear()` is the
  action behind it; the node layer has to host the `InteractiveMarkerServer`.
- `numba_free.py`: not needed, as there is no numba in Rust. Its effects on the gym are covered in
  section 3. `gym_bridge copy.py`: an old copy.
- Raycaster backends other than `rm` (`raycaster_backend` is therefore not a parameter here), and the
  `pitwall` module: events are returned as `BridgeEvent` for the node to forward.

Unfinished: nothing in scope. `cargo test -p unicorn-virtual` passes.

## 3. Verification

`baseline/.env/bin/python baseline/gen_unicorn_virtual_fixtures.py`, then
`CARGO_TARGET_DIR=target/unicorn-virtual cargo test --release -p unicorn-virtual -- --nocapture`. The
fixtures run the unmodified Python nodes with `rclpy` and messages stubbed (`baseline/ros_stubs.py`), and
the real `f110_gym`, `numba_free.py`, range_libc and OpenCV. Noise is off in the scripted runs. Numbers
below are the test's printed output.

| Node | Inputs | Result |
|---|---|---|
| Bridge: opponent spawn, speed delta, overlay, lidar toggle, removal, marker DELETEALL | 170 ticks at 80 Hz | pose and speed 1.8e-15; 2160-beam scans 1.8e-15, NaN pattern equal |
| Bridge: stop on virtual obstacle, 150 tick wedge, raceline respawn, drive away | 400 ticks | 1.8e-15; `ego_collision` equal on every tick |
| Bridge: two agents, `/initialpose` reset, opponent lidar off | 120 ticks | 1.8e-15 |
| Bridge: wall hit | 240 ticks | identical until the stop (5.6e-17), stop at tick 67 against 68 in Python |
| `render_obstacles_on_map` against `cv2.rectangle`, `cv2.fillPoly` (OpenCV 5.0) | 40 random sets including at the map edge, 5062 painted pixels | 0 pixels differ |
| Follow-the-gap | 60 scans with NaN, inf, all-short, offsets, safety radii | 4.4e-16 |
| Opponent controller, path and manual | 60 poses each | 7.7e-16 |
| Opponent vehicle: spawn, collisions, lidar toggle, own scan | 180 ticks | state 4.4e-16, scan 8.9e-16 |
| Scan overlay | 40 scans with NaN, inf, 0; mode changes; watchdog | 37 overlaid, 1.8e-15; passthrough decisions equal |
| Tracking merger | modes and watchdog; real, virtual, off-corridor obstacles | 1.8e-15 |
| Collision detector | 300 random checks (66 collisions), 110 timer ticks | 1e-12 |
| Obstacle publisher, `virtual` and `lidar` | 120 and 60 ticks, including painted cells | 1.8e-15; changed map cells equal |
| Dynamic obstacle publisher | CSV, reactive, constant speed, dummy circle, same random stream | 3.6e-15 |
| Static obstacle managers | both versions | exact |

`tests/robustness.rs` covers malformed input: empty and very short scans, missing map, bad CSV, bad `num_agent`.

**Known difference from the Python bridge.** `numba_free.py` swaps the gym's internal scan for range_libc
and disables the vehicle-vehicle ray cast in that scan. `unicorn_sim` keeps f110_gym's marcher and ray
cast, and I was told not to modify it. That scan only feeds the gym's wall collision check, not the
published scan, which comes from `RaycastEngine`. Effect: a wall hit can come a tick or two apart
(measured: tick 67 against 68 for the ego; 102 against 100 for an opponent in an earlier version of the
scripted run). Against a car in close proximity, the Rust gym's time-to-collision check can also see the
other car where Python's does not; this case is **not tested**.

**Unverified:** a real ROS 2 graph, timer behaviour under an executor, and TF lookups (the overlay test
only exercises the odometry fallback; `laser_tf` is passed in and has no separate logic). OpenCV parity was
checked against OpenCV 5.0 only. `cv::Line` clips segments that leave the image and the port skips the
outside pixels instead, which can differ at the map border; the edge case in the fixture showed no
difference, but I cannot rule it out in general. This only affects the published `/map` when the
raycaster is on.

## 4. Measured improvements

`taskset -c 2 target/unicorn-virtual/release/examples/bridge_bench` and
`taskset -c 3 baseline/.env/bin/python -W ignore baseline/bench_gym_bridge.py`, 3 runs each, on a shared
machine (AMD Ryzen 9 7950X, load average about 40). Same scenario: 2 agents at low speed, 2160 beams, 80 Hz
physics, 40 Hz scans, 0.01 m scan noise, 2000 ticks.

| Metric | Python | Rust |
|---|---:|---:|
| Bridge tick, mean (3 runs) | 772, 772, 768 us | 487, 487, 491 us |
| Bridge tick, p99 | 1164, 1171, 1153 us | 730, 731, 738 us |
| Overlay callback, 2160 beams, 2 obstacles, mean | 331, 329, 327 us | 63, 64, 64 us |
| Bridge construction, without Python imports | 196, 203, 186 ms | 18, 17, 17 ms |

Not like for like in two respects. The Python tick builds stub messages, and a real rclpy message costs
more than this stub, while the Rust tick builds no messages at all. And the two internal scans differ
(section 3): Rust's f110_gym marcher costs more than Python's range_libc call. Treat the bridge figure as
indicative. Both sides fit the 12.5 ms physics period by a wide margin, so this is not a real-time gain.

## 5. Bugs found in the original

| File:line | Problem | Failing input | Status |
|---|---|---|---|
| `gym_bridge.py:558` | `_raycast_scan` ignores `self.dynamic_obstacle`. With the default `use_raycaster: true`, an obstacle from `/dynamic_obstacle_state` is drawn on `/map` but is **invisible in the lidar** | the creating_autonomous_car dynamic obstacle publisher feeding this bridge | Preserved |
| `gym_bridge.py` (whole file) | `publish_tf` is passed by the launch file ("True only for gt localization mode") and never read: `map -> base_link` is always published, so it competes with a localizer. `drive_timeout_sec` in `sim.yaml` is also unused | `localization:=pf` in sim | Preserved; the node layer must decide |
| `gym_bridge.py:178` | `map_yaml_path.split('.')[0]` truncates at the first dot of the whole path | `/home/me/.maps/f.yaml` | Fixed: Rust takes the path as given. Results are unchanged for paths without dots |
| `gym_bridge.py:613` | `y_px = height - y_px` has no `- 1`, so the rotated dynamic obstacle on `/map` is one row (5 cm) off. Correction, see section 8: the static rectangle was not one row off, because its even span already compensates | any obstacle | Preserved |
| `gym_bridge.py:752,778` | Respawn targets the nearest raceline point, even inside the same obstacle. Measured: stop, 150 ticks, respawn, stop again. So an obstacle on the raceline is not recovered from until it is removed. The `env.reset` also zeroes the opponent's speed | obstacle on the raceline | Preserved |
| `gym_bridge.py:807` | `range_max = 30` while the raycaster's range is 10 m. `scan_overlay.py:161` uses `range_max` for no-return beams, so virtual obstacles between 10 and 30 m appear in a scan where a real wall at that distance would not | obstacle 15 m away | Preserved |
| `scan_overlay.py:67` | Default `scan_distance_to_base_link` is 0.275, the simulator's is 0.27. Only used in the odometry fallback | TF lookup failing | Preserved |
| `tracking_merger.py:113` | The corridor filter also drops real tracked obstacles, while the docstring says real output is left untouched | real obstacle with \|d\| > 1 | Preserved (in the fixture) |
| `obstacle_publisher.py:203,220` | `lidar` type publishes the full `/map` twice per tick, 100 Hz in all. The node also subscribes to `/map`, so it receives its own output | `type: lidar` | Preserved; `map_publishes` reports the count |
| `obstacle_publisher.py:201` | Painting past the end of the grid raises `IndexError` and the node dies | obstacle near the top row | Fixed: skipped |
| `opponent_controller.py:99` | `bin_diffs[0]` raises `IndexError` on a 1-beam scan, and `widths.max()` raises on 2 beams; an empty scan raises in `np.convolve` | empty or very short scan | Fixed: returns the no-gap command |
| `collision_detector.py:80` | `glb_waypoints[-2]` raises `IndexError` on a 1-point array | short `/global_waypoints` | Fixed: keeps the previous value |
| `f1tenth_gym_ros/config/ego_racecar.xacro:13` | The URDF puts the laser at 0.275 m and the simulator scans from 0.27 m (`sim.yaml`), so `base_link -> laser` is 5 mm off the scan's real origin, which the particle filter then folds into `/pf/pose/odom` | sim with `robot_state_publisher` | Preserved |
| `dynamic_obstacle_publisher.py` node default | `trajectory_csv` defaults to `global_waypoints.csv`, which no map has, so running the node without its launch file silently follows a dummy 5 m circle. The launch files set `centerline.csv` | node run directly | Preserved |

## 6. Follow-ups for the ROS 2 node layer

Parameters keep their names. Topic parameters are node-layer settings, so the Rust parameter structs only
keep those of the virtual perception nodes.

### `bridge` (`GymBridge`), name `bridge`, config `stack_master/config/SIM/sim.yaml`

Parameters: `ego_namespace ''`, `ego_scan_topic scan`, `ego_odom_topic car_state/odom`,
`ego_opp_odom_topic opp_odom`, `ego_drive_topic vesc/ackermann_cmd`, `opp_namespace opp_racecar`,
`opp_scan_topic opp_scan`, `opp_odom_topic odom`, `opp_ego_odom_topic opp_odom`, `opp_drive_topic opp_drive`,
`scan_distance_to_base_link 0.27`, `scan_fov 4.7`, `scan_beams 2160`, `map_img_ext .png`, `num_agent 1`,
`sx, sy, stheta`, `sx1, sy1, stheta1`, `kb_teleop false`; from launch `map_path`, `dynamics` (load into
`VehicleParams`), `use_external_opponent true`, `publish_tf` (unread, see section 5). Defaults: `sim_step_hz 80`, `scan_hz 40`,
`use_raycaster true`, `raycaster_backend rm`, `raycaster_max_range 10`, `raycaster_nan_on_miss true`,
`raycaster_scan_noise_std 0.01`.

Timer: one at `sim_step_hz` calling `step(now)`, mutually exclusive callback group. Scans are decimated from
it (`scan_decim`), and warn when `scan_hz` is not an integer divisor. Launch remaps `/initialpose` to
`/sim/initialpose`, and `/scan` to `ego_scan_out` (default `/scan_raw`).

| Dir | Topic | Type | QoS | Condition | Rust |
|---|---|---|---|---|---|
| Pub | `ego_scan_topic` | `LaserScan` | depth 10 | lidar on, every `scan_decim` | `tick.ego_scan`; frame `laser` or `<ns>/laser`; `range_min 0`, `range_max 30`; `intensities` = ranges |
| Pub | `<ns>/ego_odom_topic`, `/vesc/odom` | `Odometry` | depth 10 | every tick | `tick.ego`; frame `map`, child `base_link` or `<ns>/base_link` |
| Pub | `opp_scan_topic` | `LaserScan` | depth 10 | not external, `has_opp`, opp lidar on | `tick.opp_scan`; frame `<opp_ns>/laser` |
| Pub | `<opp_ns>/opp_odom_topic`, `<ego_ns>/ego_opp_odom_topic` | `Odometry` | depth 10 | not external, `has_opp` | `tick.opp` |
| Pub | `<opp_ns>/opp_ego_odom_topic` | `Odometry` | depth 10 | not external, `has_opp` | `tick.ego` |
| Pub | `/map` | `OccupancyGrid` | depth 1, TRANSIENT_LOCAL | at start, when obstacles changed | `tick.map` |
| Sub | `ego_drive_topic` | `AckermannDriveStamped` | 10 | | `drive_cb` |
| Sub | `/initialpose` | `PoseWithCovarianceStamped` | depth 10, BEST_EFFORT, VOLATILE | | `ego_reset_cb` |
| Sub | `/global_waypoints` | `WpntArray` | 10 | | `raceline_cb` |
| Sub | `/sim/ego_lidar_enable` | `Bool` | 10 | | `ego_lidar_cb` |
| Sub | `/sim/dynamic_obstacles`, `/sim/static_obstacles` | `ObstacleArray` | 10 | | `dyn_obs_cb`, `stat_obs_cb` |
| Sub | `/static_obstacles` | `MarkerArray` | 10 | | `static_obstacles_cb` |
| Sub | `/dynamic_obstacle_state` | `Marker` | 10 | | `dynamic_obstacle_cb` |
| Sub | `opp_drive_topic`, `/goal_pose`, `/sim/remove_opponent`, `/sim/opp_speed_delta`, `/sim/opp_lidar_enable` | `AckermannDriveStamped`, `PoseStamped`, `Empty`, `Float32`, `Bool` | 10 | not external | `opp_drive_cb`, `opp_reset_cb`, `remove_opponent_cb`, `opp_speed_delta_cb`, `opp_lidar_cb` |
| Sub | `/cmd_vel` | `Twist` | 10 | `kb_teleop` | `teleop_cb` |

TF every tick: `map -> [<ns>/]base_link` from `tick.ego`; `map -> <opp_ns>/base_link` from `tick.opp_tf`
when present; `[<ns>/]front_{left,right}_hinge -> front_{left,right}_wheel` with yaw `tick.ego_steer`; the
same under `<opp_ns>/` with `tick.opp_steer` when `tick.opp` is present. `tick.events`: forward to `pitwall.event`
(`ego: WALL collision`, `ego: OPPONENT collision`) and the log. The executor in the original is multi-threaded;
the Rust struct needs `&mut self`, so serialize callbacks and timer.

### `opponent_controller`

Parameters as in `OpponentControllerParams`. Timer 40 Hz: `step()`, publish when `Some`, with `speed` and
`steering_angle`. At startup and when `mode_cb` returns true publish `/sim/opp_lidar_enable: true` (volatile, depth 10).

Subs: `opp_scan_topic` `LaserScan` sensor QoS; `opp_odom_topic` `Odometry`; `global_wpnts_topic` `WpntArray`;
`/sim/opp_mode` `String`; `/sim/opp_speed_delta` `Float32`; `/opp_cmd_vel` `Twist`; all depth 10 except the scan.
Pub: `opp_drive_topic` `AckermannDriveStamped`, depth 10.

### `opponent_vehicle`

Parameters as in `OpponentVehicleParams`, plus `raycaster_dir`, which is not needed. Build the `RaycastEngine`
from `map_path`, passing `None` if empty or failing (the original warns). Timer at `rate_hz` (40): `step(now)`.

Subs, depth 10: `opp_drive_topic`, `/goal_pose`, `/sim/remove_opponent`, `ego_odom_topic`, `/sim/opp_lidar_enable`,
`/sim/static_obstacles`. Pubs: `dynamic_obstacles_topic` `ObstacleArray` frame `map`, depth 10, every tick, also
empty; `opp_odom_topic` `Odometry`, depth 10; `opp_scan_topic` `LaserScan` sensor QoS, frame `opp_laser_frame`,
`range_max = max_range`; `/vil/opponents_viz` depth 1 (debug). TF: `map -> opp_frame`,
`<ns>/front_{left,right}_hinge -> front_{left,right}_wheel`.

### `scan_overlay`

Parameters as in `ScanOverlayParams`. No timers. Needs a multi-threaded executor in the original so that TF
keeps filling during the lookup. Call `lookup_transform('map', msg.header.frame_id, stamp, 5 ms)` and pass the
result as `laser_tf`, or `None`. On `None` from `scan_cb` republish the input message unchanged; otherwise replace `ranges`.

Subs: `in_topic` sensor QoS; `obstacle_topics` `ObstacleArray` depth 10; `ego_odom_topic` depth 10;
`/vp/inject_mode` `String` depth 10. Pub: `out_topic` sensor QoS.

### `tracking_merger`

Parameters as in `TrackingMergerParams`. Timer at `rate_hz` (25): `tick(now)`, frame `map`. Subs depth 10:
`in_topic`, `virtual_topics`, `/vp/inject_mode`, `/global_waypoints`. Pub: `out_topic`, depth 10.

### `static_obstacle_manager` (both)

`virtual_perception`: params `size 0.3`, `topic`. Timer 10 Hz `publish()`. Subs `/clicked_point`,
`/sim/clear_obstacles`, depth 10. Pub `topic`, depth 10; viz `/vil/opponents_viz`, depth 1 (shared topic: per-id
DELETE only, 0.3 s lifetime).

`creating_autonomous_car`: param `obstacle_diameter_m 0.5`. Timer 10 Hz, and immediately after a click or clear:
publish `/static_obstacles` (`MarkerArray`, depth 10) from `publish_obstacles()`. Sub `/clicked_point`, depth 10.
Interactive marker server `obstacle_controls`, button at (0, -5) calling `clear()`. Viz `/static_obstacle_markers`, depth 1.

### `dynamic_obstacle_publisher`

Parameters as in `DynamicObstacleParams`; map directory `<stack_master>/maps/<map_name>`. Timer at `update_rate`
(20 Hz): `step()`. Pubs `/dynamic_obstacle_state` `Marker` depth 10, frame `map`, `scale.z` 0.5; viz
`/dynamic_obstacle_marker` depth 1. On shutdown publish `shutdown_marker()`.

### `obstacle_publisher`

Parameters `speed_scaler 0.5`, `constant_speed false`, `trajectory min_curv`, `start_s 0`, `type lidar`.
The constructor waits for `/global_waypoints`, the `trajectory` topic, and for `lidar` also `/map`, then call
`ObstaclePublisher::new`. Timer 50 Hz: `step()`. Subs depth 10: `/car_state/odom_frenet` (stored, unused),
waypoint topics. `/map` both directions: RELIABLE, KEEP_LAST 1, TRANSIENT_LOCAL. Pubs depth 10:
`/perception/obstacles` frame `frenet`, `/dummy_obstacle_markers`, `/opponent_waypoints` frame `frenet`.
`tick.map_publishes` is how often to publish `map()`.

### `collision_detector`

Name in the original is `collisiond_detector`. Waits for `/global_waypoints`. Timer 50 Hz: `step()`.
Subs depth 10: `/perception/obstacles`, `/car_state/odom_frenet`, `/global_waypoints`. Pubs depth 10:
`/opponent_collision` `Bool`, `/opponent_dist` `Float32`, `/collision_marker` (debug).

## 7. ROS 2 nodes

Nodes are in `ros/src/bin/`. Build: `docker/run.sh ros/build.sh --bin <executable>`. Topics, QoS and parameters are those of section 6, unless noted here. All are single-threaded `LocalPool`. All skip their RViz markers with `markers: false`. Helpers `node_util` and `tf` were appended to `ros/src/lib.rs`.

| Executable | Source | Node name | Smoke test confirmed (docker, `ROS_DOMAIN_ID=17`) |
|---|---|---|---|
| `gym_bridge` | `gym_bridge.rs` | `gym_bridge` (launch: `bridge`) | Loaded with the launch's arguments: `__node:=bridge`, `sim.yaml`, `/scan:=/scan_raw`, `/initialpose:=/sim/initialpose`. 80.0 Hz odometry and TF, 40.0 Hz scans, scan stamp and frame `laser`. Latched `/map` 600x600. Drives from `/vesc/ackermann_cmd`. Geometric stop 0.439 m from an obstacle (expected 0.44). Respawn and the repeat-stop bug. Wall event on `/pitwall/events`. Internal opponent mode with `num_agent:=2`: `/opp_racecar/odom`, `/opp_racecar/opp_odom`, `/opp_odom`, `/opp_scan`, opponent TF and wheel TF, `/goal_pose`, `/opp_drive`, `/cmd_vel` |
| `scan_overlay` | `scan_overlay.rs` | `scan_overlay` | `/scan_raw -> /scan`. Passthrough without obstacles. With a box 8 m ahead and the ego at 2 m/s, the centre beam matched ray-box geometry from the true pose at the scan's stamp to under 1e-5 m, in 120 of 120 scans, including with `ego_odom_topic` pointed at nothing, so the TF path works and not just the fallback |
| `tracking_merger` | `tracking_merger.rs` | `tracking_merger` | Virtual obstacle merged in with Frenet fields filled after `/vp/inject_mode: merge`; publishes at 25 Hz |
| `opponent_vehicle` | `opponent_vehicle.rs` | `opponent_vehicle` | Spawn from `/goal_pose`, driven by `/opp_drive`, `/sim/dynamic_obstacles`, `/opp_scan`, odometry and TF, removal empties the obstacle array |
| `opponent_controller` | `opponent_controller.rs` | `opponent_controller` | Path mode (0.5 m/s command) and FTG mode via `/sim/opp_mode`; map file fallback to `global_waypoints.json` |
| `static_obstacle_manager` | `static_obstacle_manager.rs` | `static_obstacle_manager` | `/clicked_point` to `/sim/static_obstacles`; `/sim/clear_obstacles` empties it |
| `cac_static_obstacle_manager` | `cac_static_obstacle_manager.rs` | `static_obstacle_manager` | `/clicked_point` to `/static_obstacles`, which `gym_bridge` then overlaid in the scan and rendered on `/map`. Run under a remapped name since the two share a name |
| `collision_detector` | `collision_detector.rs` | `collisiond_detector` (launch: `collision_detector`) | `/opponent_collision` true when on the obstacle, `/opponent_dist` 141.421 when clear |
| `obstacle_publisher` | `obstacle_publisher.rs` | `obstacle_publisher` | `type:=virtual`: `/perception/obstacles`, `/opponent_waypoints` (777 points). `type:=lidar`: `/map` latched with the 16 painted cells |
| `dynamic_obstacle_publisher` | `dynamic_obstacle_publisher.rs` | `dynamic_obstacle_publisher` | Loaded 1680 waypoints from the creating_autonomous_car `centerline.csv`; 20 Hz `/dynamic_obstacle_state`, read by `gym_bridge` |

**Marker topics used as data:** `/static_obstacles` (`MarkerArray`) and `/dynamic_obstacle_state` (`Marker`), both read by `gym_bridge`. Neither depends on the `markers` setting.

**Differences from the originals:**
- `cac_static_obstacle_manager` is a new executable name, because both packages call theirs `static_obstacle_manager`. Its RViz "Clear Obstacles" interactive button is left out, as r2r has no server for it; `/sim/clear_obstacles` (`Empty`) is added instead.
- `dynamic_obstacle_publisher` has a new parameter `maps_dir` (default `stack_master/maps`), as a binary cannot derive the path from its own file. It does **not** send the DELETE marker on shutdown: `spin` has no shutdown hook. `gym_bridge` keeps the last obstacle after that node exits.
- `scan_overlay` does not block for TF: a scan waits in a queue retried by a 1 ms timer, for at most 5 ms, then falls back to odometry. Scans keep their order.
- `obstacle_publisher` in `lidar` mode publishes `/map` twice per tick as the original does, but both carry the final map. The original's first publish carries the map with the obstacle cleared.
- `gym_bridge` sends all of a tick's transforms in one `TFMessage`, and the initial `/map` on the first tick rather than in the constructor. New optional parameters: `gym_scan_noise_std`, `seed`.
- `publish_tf` stays unread, as recorded in section 5: `map -> base_link` is always published.
- Original nodes that wait in their constructor for messages (`collision_detector`, `obstacle_publisher`) instead idle in their timer until those messages arrive.

**Not exercised:** the real launch files (the Python packages are not built here, so I started each node by hand with the launch's arguments); RViz; a full stack run with the planner and controller; `robot_state_publisher` (a static transform stood in for it); `use_raycaster:=false`; `obstacle_publisher` with `trajectory` other than `min_curv`; opponent manual teleop on `/opp_cmd_vel`; dynamic publisher `reactive`. Clippy is not installed in the docker image and there is no ROS on the host, so `ros/src/bin/` has not been through clippy; it builds without warnings.

## 8. Fixes

All flags default to `false`, and with them off the bridge behaves as before: the parity tests pass unedited. Tests are in `crates/unicorn-virtual/tests/fixes.rs`.

**How to set them:** fields of `unicorn_virtual::bridge::BridgeParams`, and ROS parameters of the same name on the `gym_bridge` node: `fix_publish_tf`, `fix_dynamic_obstacle_lidar`, `fix_scan_range_max`, `fix_obstacle_row`. `fix_publish_tf` acts on the existing parameter `publish_tf` (`BridgeParams::publish_tf`, default true; a launch string `'false'` also works).

| Flag | Defect | What changed | Test | Measured before and after | Known risk |
|---|---|---|---|---|---|
| `fix_publish_tf` | `gym_bridge.py`: `publish_tf` never read | `map -> base_link` is sent only when `publish_tf` is true. Opponent and wheel TFs are unchanged. `BridgeTick::publish_ego_tf` carries the decision | `publish_tf_is_honoured_only_with_the_flag` | Off: sent whatever `publish_tf` says. On, `publish_tf:=false`: smoke test saw no `map` transform on `/tf` | With it false, something else must publish `map -> base_link` or the whole TF tree loses the car. `ekf_pf.yaml` has `publish_tf: true` but the EKF is not part of these tests. `ros/launch/race_sim.launch.xml` currently passes true |
| `fix_dynamic_obstacle_lidar` | `gym_bridge.py:558` | The `/dynamic_obstacle_state` marker is a rotated box in the raycaster's scan, for ego and opponent scans | `dynamic_obstacle_reaches_the_lidar_only_with_the_flag`, `removing_the_obstacle_clears_it_from_the_scan` | Box 3 m ahead: centre beam reads the far wall off, 2.43 m on (expected 3 - 0.27 - 0.3). Same in the node smoke test, 2.44 m with noise | The obstacle now appears to perception, but the ego can still drive through it: no collision is added for this topic. A box costs a few tens of us per scan (from the overlay figure in section 4; not timed separately). The last box stays if its publisher dies, as `dynamic_obstacle_publisher` sends no DELETE (section 7) |
| `fix_scan_range_max` | `gym_bridge.py:807`, `:820` | `range_max` is `raycaster_max_range` when the raycaster is on, else still 30 | `scan_range_max_stops_virtual_obstacles_beyond_the_lidar_range`: obstacle 15 m out on a NaN beam shows up off, stays NaN on | `range_max` 30 to 10 in the node smoke test | Virtual obstacles beyond 10 m disappear from `/scan`, which is the intent, but a planner may have benefited from seeing them early. A consumer that compares ranges against `range_max` with a strict test will treat a 10 m reading differently; I found no such consumer in `crates/`, but did not check Python originals |
| `fix_obstacle_row` | `gym_bridge.py:613` | The dynamic obstacle's polygon is centred one row up, on its true image row. The static rectangle is deliberately unchanged | `obstacle_row_centres_the_polygon_and_leaves_the_rectangle` | Mean y error of the painted footprint over positions within a cell: polygon -1.000 cell off, 0.000 on. Rectangle -0.500 either way | Display only with the raycaster on. With `use_raycaster: false` this map also feeds the gym's distance transform, so scans move 5 cm with the polygon |

**This fix is narrower than requested, and my section 5 entry was partly wrong.** I wrote that obstacles on `/map` are a row off. Measuring it showed that holds only for the rotated polygon. The static rectangle spans an even number of cells, which offsets it half a cell, and it matches its own x axis at -0.5 cell. Moving it a row would flip the error to about +0.5 cell without reducing it, so I left it. Removing that half cell needs a different rectangle, which is outside this defect.

**Effect on PF accuracy:** none of these flags was in the PF evaluation of `docs/reports/unicorn-pf.md`, section 8, which runs on recorded scans with no dynamic obstacle. `fix_dynamic_obstacle_lidar` would matter to the filter once a dynamic obstacle is on track: the filter would see an unmapped object where before it saw the wall. Not measured.

**Decided not to fix:** the remaining section 5 entries (respawn loop on the raceline, 0.275 m URDF offset, overlay default 0.275, merger dropping real obstacles, `lidar` publishing `/map` at 100 Hz, node default CSV). They were not requested.

