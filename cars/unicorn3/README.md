# unicorn3

The car profile of unicorn3 for the Control Board (`pitwall/docs/CONTROL_BOARD.md`). Everything runs in the car
image `unicorn-car:jazzy` (`docker/build_car_image.sh`): no conda and no ROS on the host.

| File | |
|---|---|
| `board.sh` | starts the board with the car image, the devices and loopback-only DDS |
| `unicorn3_car.yaml` | manifest: VESC, IMU, Mid-360 (+ `/scan`), static TF, wheel-odometry pose, drive gate, Pitwall bridge, bench buttons |
| `sensors/` | one launch file per sensor; `MID360_config.json` (car 192.168.1.2, lidar 192.168.1.197, wired) |
| `cyclonedds-local.xml` | DDS on loopback only: ROS traffic never reaches the WiFi |
| `odom_relay.py` | bench only: `/vesc/odom` as the pose until the car has a map |

Hardware facts and open points:

- VESC: `/dev/VESC` (udev rule on the car, STMicroelectronics). IMU: `/dev/serial/by-id/usb-Lord_Microstrain_...`.
  Do not use `/dev/ttyACMn`: the order changes with which device powers up first.
- VESC and Mid-360 need the battery. Without it the board shows them **degraded** and the drive gate holds the car
  stopped (zeros at 50 Hz); the IMU runs from USB power.
- **`base_link -> livox_frame` is not measured** (`sensors/tf.launch.xml`, placeholder = 2D laser mount). Measure
  it before using `/scan` for mapping or localization.
- Bench buttons (wheels, steering) publish on `/vesc/ackermann_cmd`: stop the drive gate first, wheels off the ground.
