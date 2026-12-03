# ROS 2 node layer rules

Nodes live in `ros/src/bin/<executable>.rs`, one binary per original node, and wrap the ROS-free
crates in `crates/`. See `ros/src/bin/controller_manager.rs` for the pattern and `ros/src/lib.rs` for
helpers (`convert`, `markers`, `params_to_yaml`, `spin`). Keep algorithm code out of nodes.

## Compatibility
- Keep the original node name, executable name, topics, message types, timer rate, and parameter
  names, so launch files, RViz, other nodes and the car keep working. Take them from section 6 of your
  crate's report and confirm against the original source.
- **Match QoS against the actual peers.** A transient-local subscriber does not match a volatile
  publisher, so copy each original's QoS instead of improving it. Check both ends of each topic.
- Parameters come through `--params-file` or `-p`. Build your params with `params_to_yaml(&node)`.
- A topic consumed only by RViz may be simplified. Use `markers::line` instead of one marker per point
  when per-point data is not needed. Skip marker work if `markers::enabled(&params)` is false.
- A marker topic that another node reads as data must keep working; list it in your final message.

## Behaviour
- Port parity comes first: nodes must not change algorithm behaviour. Bugs stay as recorded for now.
- A node must not die on bad input. Log and keep running, except for bad configuration at startup,
  which should exit with a clear error. A library `Err` that the original would crash on is logged at
  a throttled rate (at most about once per second, e.g. a tick counter). No `unwrap` on messages.
- Single-threaded `LocalPool` like the example, unless the original needs otherwise. Do not block in
  callbacks. Long computation such as GP fitting must not stall the other callbacks of its node if the
  original kept them responsive; say how you handled it.

## Build and test
- `docker/run.sh ros/build.sh --bin <executable>` builds one node as the host user. Docker is the only
  place with ROS; there is no host ROS. Do not change `ros/Cargo.toml` dependencies you do not need:
  every crate in `crates/` is already listed. Add new helpers to `ros/src/lib.rs` only if at least two
  of your nodes need them, appending at the end, since other agents edit this file too. A build failure
  in another agent's binary does not affect `--bin <yours>`.
- If `ros/build.sh` reports that a message package such as `std_srvs` is missing, tell me instead of
  editing the filter or the image.
- Smoke test every node for real, in docker, before calling it done: start it, feed its inputs (a
  throwaway script under your scratchpad, or `ros2 topic pub`, is fine), and confirm its output with
  `ros2 topic echo --once`. For parallel runs use a unique `ROS_DOMAIN_ID` (`ROS_DOMAIN_ID=<id>
  docker/run.sh ...`, which is passed through), as other agents test at the same time. Assigned ids:
  perception 11, state machine 12, planner 13, overtake 14, prediction 15, utils 16, localization 17,
  globalplan 18. Containers share the host network.
- Stop every container you start. Do not run git commands, and do not edit outside `ros/src/bin/`,
  the end of `ros/src/lib.rs`, your crate, and your report.

## Report
Append `## 7. ROS 2 nodes` to your crate's report: a table of executable, source file, topics in and
out with QoS, parameters, what the smoke test confirmed, and anything left out. State plainly what was
not exercised. Final message: what is done, what was not, and any marker topic used as data.

## Message package: `ur_msgs` (renamed from `f110_msgs`, 2026-11-07)

- `ros/msgs/ur_msgs` is a copy of `unicorn-racing-stack/race_utils/f110_msgs` with the same 17 `.msg` files, field for field, under a new package name. `ros/msgs/frenet_conversion_msgs` is a copy whose dependency now points at `ur_msgs`. `ros/build.sh` builds both, and the originals are untouched.
- Topic names and fields are unchanged, but the DDS type name now includes the package (`ur_msgs::msg::dds_::WpntArray_`). Because of that, **Rust nodes cannot exchange these topics with original Python or C++ nodes that still use `f110_msgs`**, and you cannot mix a single original node into the Rust graph. Stacks run whole: either all Python or all Rust. Topics that use only standard messages (`/scan`, `/odom`, `/drive`, and so on) still interoperate.
- An RViz config or tool that names `f110_msgs/...` types needs updating to `ur_msgs/...`.
- Name collision: Universal Robots ships a ROS package `ur_msgs` (`ros-jazzy-ur-msgs`). If that package is installed in the same environment, the two will clash. Rename again (for example to `unicorn_msgs`) if UR arms ever share the workspace.
- `ros/run_scenario.py` imports `ur_msgs` and falls back to `f110_msgs`, so the same recorder works on both stacks.

## Cameras (proposal, 2026-12-04)

Contract for camera topics on the car (unicorn3: ZED 2 and OAK-D Pro, `cars/unicorn3/cameras/`). Proposed by the
camera owner, not agreed yet; the current scripts still use the old frame names (last column).

**Topics.** One namespace per camera, `<cam>` = `zed2`, `oak`. Standard `sensor_msgs` only.

| Topic | Type | Rate | Now |
|---|---|---|---|
| `/<cam>/<stream>/image_raw` | `Image` (bgr8 / mono8), unrectified | camera rate | |
| `/<cam>/<stream>/image_raw/compressed` | `CompressedImage` (`jpeg`) | camera rate | ZED left/right, OAK rgb |
| `/<cam>/<stream>/image_rect` | `Image`, rectified | camera rate | OAK left/right |
| `/<cam>/<stream>/camera_info` | `CameraInfo`, one per image, **same stamp** as its image | with the image | yes |
| `/<cam>/depth/image_raw` | `Image` `16UC1` [mm], 0 = no depth, `frame_id` of the image it is aligned to | camera rate | OAK |
| `/<cam>/depth/image_raw/compressedDepth` | `CompressedImage` (16-bit PNG, `image_transport` compressedDepth) | | |
| `/<cam>/imu` | `Imu` (raw; orientation unknown, `orientation_covariance[0] = -1`) | sensor rate | yes |

`<stream>` = `left`, `right`, `rgb`. Images 30 Hz; IMU at the sensor's own rate (ZED ~400, OAK 200).
QoS: reliable, depth 10 (images), depth 200+ (IMU); a subscriber that only views may use best effort.

**Frames** (REP 103/105). Per camera one body frame and one optical frame per stream:

| Frame | Meaning | Now |
|---|---|---|
| `<cam>_link` | camera body, x forward, y left, z up; static TF `base_link -> <cam>_link` from the measured mount | none |
| `<cam>_<stream>_optical_frame` | image frame, z forward, x right, y down; static TF from `<cam>_link` (factory extrinsics) | `<cam>_<stream>_optical` |
| `<cam>_imu_link` | camera IMU axes; static TF from `<cam>_link` | `<cam>_imu` |

A single-stream camera may use `<cam>_optical_frame`. The camera TFs are static and published once
(`/tf_static`) by the camera launch, so a bag that records `/tf_static` carries them.

**Stamps.** `header.stamp` = **exposure time** of the frame (middle of exposure when the driver gives it, else the
driver's capture time), on the car's system clock (the same clock as the lidar and IMU stamps). Both images of a
stereo pair carry the same stamp; `camera_info` copies the image stamp exactly. Never stamp at publish time. Each
driver states how its clock is mapped (now: ZED library clock -> wall with one offset at start, OAK depthai
host-synchronised steady clock -> wall) and the measured latency goes to `docs/LATENCY.md`.

**Default recording preset (target ≤ 10 MB/s for all cameras).** Measured 2026-12-01 with everything on: 36 MB/s
for the whole bag, ~31 MB/s of it the uncompressed OAK rectified pair (2 × 7.7 MB/s) and depth (15.4 MB/s).

| Preset | On | Estimate |
|---|---|---|
| `default` | ZED left+right JPEG 1280x720 30 Hz (quality 80), OAK rgb MJPEG 1920x1080 30 Hz (quality 80), both IMUs, all `camera_info`, `/tf_static` | ≤ 10 MB/s (to measure) |
| `depth` | `default` + OAK depth as `compressedDepth` 15 Hz | + ~2-3 MB/s (to measure) |
| `full` | everything uncompressed (OAK rectified pair and depth 30 Hz) | ~36 MB/s, short runs only |

Sizes of the JPEG streams were not measured separately; the first change measures each topic and fixes the numbers
here. Large images read by more than one node on the car: consider iceoryx (`docs/DDS.md`).
