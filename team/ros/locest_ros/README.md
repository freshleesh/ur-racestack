# locest_ros — state estimation for UNICORN (localization + obstacles)

This package is the car's state estimation. It provides:

- **where the car is**: pose and speed in the `map` frame, the same frame as the raceline;
- **what is on the track**: obstacles inside the race area.

Read this before you write or change a planner or controller.

```
                      ┌──────────────────────────── locest_node (/locest) ───────────────────────────────┐
/scan (GL-5, 40 Hz) ──┤ deskew per beam ─► lidar odometry (LO) on its own local map (= "submap", 5 s)   │
/microstrain/imu/     │                    prediction: gyro yaw rate + LO speed (no wheel)              │──► /car_state/odom  (pose + speed, ~100 Hz)
  data_raw (yaw rate)─┤                    the submap is matched to the curve map at every scan ──►     │──► TF map -> base_link
/vesc/odom ───────────┤ (wheel: only "is the car standing still?" for the gyro bias)  map <- odom (slow)  │──► /locest/submap, /locest/scan, lap paths
/vesc/sensors/core ───┘                                                                                  │
                      └──────────────────────────────────────────────────────────────────────────────────┘
                                                       │ /car_state/odom 
/scan ─────────────────► obstacle_node (/obstacles): points > margin inside the track ─► clusters ─► tracks
                                                       ──► /obstacles/tracks, /obstacles/poses, /obstacles/markers
```

Map: `maps/<map>/locest/curves.npz`, the two closed track-boundary curves. It is the same `map` frame as
`maps/<map>/raceline/raceline.csv`.

## Start (RViz System panel, or by hand)

| Profile (manager) | Command | Notes |
|---|---|---|
| `low_level` | `ros2 launch unicorn_bringup low_level.launch.py` | sensors, VESC, cmd_gate |
| `locest_curve` **(use this)** | `ros2 launch locest_ros locest.launch.py map:=<map> source:=curve submap:=5.0 child_frame:=base_link` | two-stage (below) |
| `locest_simple` | `... estimator:=simple ...` | the old plain filter (every scan matched to the map, wheel prediction). Kept for comparison only. |
| `obstacles` | `ros2 launch locest_ros obstacles.launch.py map:=<map> margin:=0.30 confirm:=3` | needs a localization running |

Starting locest:

1. Keep the car still for about 1 s, so the gyro bias can be measured.
2. Give the pose with RViz **2D Pose Estimate**, which publishes `/initialpose`.

If the start pose is badly wrong, the localization does **not** recover by itself; give the pose again. The log prints `lap N: 8.62 s` at every completed lap.

## Topics

Since 2026-12-04 the pose topic is `/car_state/odom`, the topic of racestack's localization
([unicorn-racing/ur-racestack](https://github.com/unicorn-racing/ur-racestack)), so locest and racestack's `slam_node`
are interchangeable for everything that reads the pose (bags before that day have it as `/locest/odometry`).

### locest_node (`/locest`)

| Topic | Type | Frame | Rate | Content |
|---|---|---|---|---|
| `/car_state/odom` | nav_msgs/Odometry | `map` → `base_link` | IMU rate (~100 Hz) | **The pose to use.** Position and yaw of `base_link`; covariance in `pose.covariance` (x, y, yaw entries). `twist.linear.x` = forward speed from the lidar odometry (**not** the wheel); `twist.angular.z` = gyro yaw rate (bias removed). |
| TF `map → base_link` | tf2 | | same | Same pose as `/car_state/odom`. |
| `/locest/submap` | sensor_msgs/PointCloud2 | `map` | 5 Hz | The local map that is matched to the curve map (last `est.two_sub_T` s of scans, one point per 5 cm). Debug / RViz. |
| `/locest/scan` | sensor_msgs/LaserScan | `gl5_laser` | 40 Hz | `/scan` with the beams outside `est.min_range..est.max_range` set to inf, i.e. the beams locest really uses. |
| `/locest/path_current` | nav_msgs/Path | `map` | 2 Hz | The lap being driven. |
| `/locest/path_previous` | nav_msgs/Path | `map` | per lap, latched | The last full lap. A lap starts where the car first drove and ends when the car crosses that start line again. |
| `/locest/curves` | visualization_msgs/MarkerArray | `map` | latched | The map's boundary curves (RViz). |
| `/locest/grid` | nav_msgs/OccupancyGrid | `map` | latched | 2D grid of the map (RViz only). |

### obstacle_node (`/obstacles`)

| Topic | Type | Frame | Content |
|---|---|---|---|
| `/obstacles/tracks` | std_msgs/Float32MultiArray | `map` | **For planners.** One row of 8 values per confirmed obstacle: `[id, x, y, vx, vy, radius, hits, missed]`. `layout.dim[0].size` is the number of rows. `id` is stable while the obstacle stays in view. |
| `/obstacles/poses` | geometry_msgs/PoseArray | `map` | Centres only. |
| `/obstacles/markers` | visualization_msgs/MarkerArray | `map` | Cylinders + "id speed" text (RViz). |
| `/obstacles/points` | sensor_msgs/PointCloud2 | `map` | This scan's candidate points (inside the race area, before clustering). Debug. |

All obstacle topics are published once per scan (40 Hz), including when the list is empty.

## How the pose is made (two-stage, `est.two = true`)

1. **Lidar odometry (LO)**: every scan is matched (point-to-line ICP) to the LO's own local map, i.e. the scans of the
   last `est.two_sub_T` seconds. The prediction for the match uses the gyro yaw rate and the LO's own speed. The
   wheel is not used (`est.two_odo = 1`), because on 2026-12-02 the wheel read 4–15 % long (tyre slip).
2. **Map alignment**: the whole local map is matched to the curve map at every scan. The result moves a single
   transform `map <- odom` through a Kalman filter that allows only slow changes (0.02 m/√s, 0.5°/√s).
   One moved wall therefore cannot bend the pose, and the output has no big steps.
3. **Output**: `map <- odom` ∘ LO pose, propagated with the gyro between scans.

Measured offline on the 2026-11-28 to 2026-12-02 bags:

| | value |
|---|---|
| Scan-to-map fit on the unchanged track | 0.88 (points within 5 cm) |
| Same place, lap to lap | 1–2 cm (median, map-free check) |
| Largest output step | ≤ 8.5 cm (p99.9 4.5 cm) |
| LO drift alone | 0.3–0.4 % of the distance |
| Speed (`twist.linear.x`) error | 0.13 m/s mean, about 40–60 ms behind the true speed |
| Update time | ~10 ms per scan on the car |

## Using it in a planner / controller

- **Pose**: subscribe to `/car_state/odom`; the TF `map → base_link` carries the same pose. Positions are in the
  raceline frame, so `raceline.csv` (columns `s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2, d_left, d_right`)
  can be used directly.
- **Freshness**: check the message age yourself. `ff_controller` stops when the pose is older than 0.2 s
  (`pose_timeout`).
- **Speed**:
  - `twist.linear.x` is the slip-free speed from the scans.
  - `/vesc/odom` is the wheel speed: faster to react, but it reads several % long when the tyres slip.
  - `ff_controller` currently uses `/vesc/odom`.
- **Small steps**: the pose can still move by a few cm (rarely up to ~8 cm) when the map alignment corrects itself.
  A controller should filter its error terms rather than differentiate the raw pose.
- **`base_link`**: defined in `team/config/sensors_tf.yaml` (our stack) / `cars/nuc14/sensors/tf.launch.xml` (racestack); the GL-5 is 0.27 m ahead of it (2026-12-04).
- **Obstacles**: read `/obstacles/tracks` and convert each `(x, y)` to raceline coordinates `(s, d)` with the
  raceline points.
  - Velocities are noisy: a standing obstacle shows up to ~0.3 m/s, because the visible part of it changes while the
    car drives by. Treat |v| < 0.5 m/s as static.
  - `radius` is the radius of the points seen, not of the whole object.

## Live parameters (no restart)

Set them from the RViz System panel sliders, or with `ros2 param set`. The panel sliders show the node's real value
(they read it back every 2 s).

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| `/locest` | `est.two_sub_T` | 5.0 s | submap / LO local map length (panel slider "submap") |
| `/locest` | `est.max_range` | 12 m | beams farther than this are ignored (panel slider "scan range"). 2.5–5 m also works on this narrow track. |
| `/locest` | `est.two_q_xy`, `est.two_q_yaw` | 0.02 m/√s, 0.5°/√s | how fast `map <- odom` may move (larger = follows the map faster, more steps) |
| `/locest` | `est.two_odo` | 1 | LO prediction: 0 wheel, 1 none (LO speed), 2 IMU acceleration, 3 wheel × learnt scale |
| `/obstacles` | `margin` | 0.30 m | a point must be this far inside the track (from the map boundary) to count (panel slider) |
| `/obstacles` | `confirm` | 3 scans | a cluster must be seen this many times before it is an obstacle (panel slider) |
| `/obstacles` | `min_pts`, `gap`, `gate`, `miss_max`, `max_range` | 3, 0.15 m, 0.6 m, 8 scans, 8 m | cluster size / spacing, track matching gate, how long a lost obstacle is kept, scan range |

Every `est.*` field of `CurveParams` (curve_est.py) and `Params` (estimator.py) is a ROS parameter. Changes are
logged as `est.<name> = <value>` in the locest log; note that `two_sub_T` has a capital T when you grep.

## Known limits

- **Map changes**:
  - A wall that moved **into** the track by more than `margin` is reported as an obstacle.
  - The localization tolerates moved walls (the submap is matched as a whole), but big changes, e.g. 30–50 cm at the
    bottom of the track on 2026-12-02 21:00, make the fit worse.
  - Re-map when the track was rebuilt.
- **Lost pose** (after a crash, or a wrong 2D Pose Estimate):
  - the pose does not come back by itself;
  - all walls are then seen as obstacles.
- **Blind spot**: the GL-5 sees 270°, so nothing behind the car is detected.
- **The simple filter** (`locest_simple`):
  - depends on the wheel, and loses the long straight when the tyres slip;
  - use it for comparison only.

## Files

| File | What |
|---|---|
| `locest_ros/node.py` | locest_node: ROS I/O, parameters, lap paths |
| `locest_ros/estimator.py` | IMU/wheel prediction, deskew, base filter |
| `locest_ros/curve_est.py` | curve-map estimator; all `est.*` parameters with the history of their defaults |
| `locest_ros/twostage.py` | two-stage: LO + slow map alignment |
| `locest_ros/lo.py` | lidar odometry (scan-to-local-map ICP) |
| `locest_ros/curvefield.py` | signed distance + normal field of the boundary curves |
| `locest_ros/fg.py` | sliding-window factor graph (`estimator:=fg`, not used by default) |
| `locest_ros/laps.py` | lap split for the path topics |
| `locest_ros/obstacles.py`, `obstacle_node.py` | obstacle detection |
| `launch/locest.launch.py`, `launch/obstacles.launch.py` | launch files (args documented at the top) |
