# unicorn3

The car profile of unicorn3 for the Control Board (`pitwall/docs/CONTROL_BOARD.md`). Everything runs in the car
image `unicorn-car:jazzy` (`docker/build_car_image.sh`): no conda and no ROS on the host.

Since 2026-12-03 the car runs **ur-pit v2** (`ur_pit.sh`, `ur-pit.yaml`) on :7600 at every power-on. The v1 board
(`board.sh`, `unicorn3_car.yaml`) is kept for reference and is not started.

| File | |
|---|---|
| `ur_pit.sh` | ur-pit v2: `password`, `up` (now and at every power-on), `down`; normally called as `ur ...` (`bin/ur`) |
| `ur-pit.yaml` | v2 manifest: VESC, IMU, Mid-360, TF, joystick, SLAM, drive gate, ur-pit adapter and bridge, bench buttons |
| `board.sh`, `unicorn3_car.yaml` | v1 board and manifest (retired) |
| `sensors/` | one launch file per sensor; `MID360_config.json` (car 192.168.1.2, lidar 192.168.1.197, wired) |
| `cyclonedds-local.xml` | DDS on loopback only: ROS traffic never reaches the WiFi |
| `odom_relay.py` | bench only: `/vesc/odom` as the pose until the car has a map |
| `cameras/` | ZED 2 and OAK-D Pro publishers and recorder (`cams.sh`), not in `ur-pit.yaml` yet |

Hardware facts and open points:

- VESC: `/dev/VESC` (udev rule on the car, STMicroelectronics). IMU: `/dev/serial/by-id/usb-Lord_Microstrain_...`.
  Do not use `/dev/ttyACMn`: the order changes with which device powers up first.
- VESC and Mid-360 need the battery. Without it the board shows them **degraded** and the drive gate holds the car
  stopped (zeros at 50 Hz); the IMU runs from USB power.
- **`base_link -> livox_frame` is not measured** (`sensors/tf.launch.xml`, placeholder = 2D laser mount). Measure
  it before using `/scan` for mapping or localization.
- Bench buttons (wheels, steering) publish on `/vesc/ackermann_cmd`: stop the drive gate first, wheels off the ground.

## ur-pit v2 and the car's password

```bash
bin/ur install       # once: puts `ur` on the PATH (~/.local/bin/ur)
ur password-reset    # set or change it (asked twice); applies at once, everyone is logged out
ur up                # board :7600, bridge :7401; laptops open http://unicorn3.local:7600/ and log in
ur status | logs | down
```

From a laptop: `ssh -t unicorn3@<car-ip> .local/bin/ur password-reset`.

**Install or update ur-pit on the car** (build on a workstation; done this way on 2026-12-03):

```bash
# 1. on the workstation: the ur-pit ROS nodes with racestack's messages (so the board can measure racestack topics),
#    and the web viewer
cd ur-pit
UR_PIT_ROS_IMAGE=unicorn-rust:jazzy UR_PIT_MOUNT=<folder with unicorn-rs>:/work:ro \
  UR_PIT_SOURCE=/work/unicorn-rs/ros/.msgs/install/setup.bash UR_PIT_EXTRA_MSGS="ur_msgs;vesc_msgs;frenet_conversion_msgs" \
  ros/build.sh                                   # -> ros/target-ur_msgs-vesc_msgs-frenet_conversion_msgs/release/
(cd web && npm ci && npm run build)              # -> web/dist
# 2. copy to the car (ur_pit.sh reads ~/ur-pit/bin and ~/ur-pit/web)
R=ros/target-ur_msgs-vesc_msgs-frenet_conversion_msgs/release
rsync -a $R/ur_pit_board $R/ur_pit_bridge unicorn3@<car-ip>:ur-pit/bin/
rsync -a <unicorn-rs>/ros/target/release/ur_pit_adapter unicorn3@<car-ip>:ur-pit/bin/
rsync -a --delete web/dist/ unicorn3@<car-ip>:ur-pit/web/
# 3. on the car: restart to use them (the password stays)
ur up
``` (`ur` runs `cars/<hostname>/ur_pit.sh`.)
Everything about logins (forgotten password, sessions, what is protected): ur-pit `docs/ACCESS.md`
([한국어](https://github.com/unicorn-racing/ur-pit/blob/main/docs/ACCESS.ko.md)).

## Stopping the car: who does what

- **Joystick (primary).** On the real car the drive gate (`crates/unicorn-safety`, fail-closed) passes autodrive
  commands only while the autodrive button (RB) is held, and stops when the joystick is silent for 0.5 s. Releasing
  RB is the e-stop while driving: one hand, no network.
- **ur-pit E-STOP (secondary, for the pit).** Stops the modules that feed the motion topic and sends zeros; needs a
  login. For stopping the whole stack from the pit, not for reacting while driving.
- **Bench buttons** (wheels, steering) bypass the gate: they run only while the web button is held (deadman) and need
  the car stopped; stop the drive gate first and keep the wheels off the ground.

Power-on: ur-pit comes back by itself (checked 2026-12-03: reboot at 12:44:02, board up 16 s later, login and the
bridge working).

## 2D SLAM and the map in Pitwall

The **2D SLAM** module (`slam.launch.xml`) builds a map by default (`--var slam_mode=mapping`); Pitwall's RACE map shows
the map as it grows (walls white, explored floor tinted) with the current scan on top, and **SCAN ↔ MAP %** (scan points
on a wall): near 100 % = the pose fits the map, falling = lost or the map is wrong there. Save the map:

```bash
docker exec ur-cb-stack-1 bash -lc 'ros2 service call /slam/write_map std_srvs/srv/Trigger'   # -> cars/unicorn3/maps/map.pbstream, .pgm/.yaml
cars/unicorn3/board.sh --var slam_mode=localization --var slam_map=/work/unicorn-rs/cars/unicorn3/maps/map.pbstream ...
```

Not measured yet for the Mid-360: its mount TF, its scan time offset (the slice is stamped at the start of its 100 ms
frame: slam_node logs "late scan 102 ms"), The MicroStrain z axis points up (checked): SLAM takes the heading from its yaw rate.

## Bench results (2026-11-25, on the stand)

`bench_test.py step|timeout|gate` (inside the container). Speed steps 0.5 / 1.0 / 0 m/s: first motion 24-64 ms,
10-90 % rise 60-80 ms, steady error <= 0.02 m/s. Commands stop with no zero: the wheel stops after 1.29 s (the VESC's
own timeout + spin-down). Gate running, no deadman, high-level 0.5 m/s for 2 s: 126 gate outputs, all 0, wheel still.
