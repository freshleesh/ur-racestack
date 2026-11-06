# Sensor calibration scripts

Run inside the `unicorn` env (`source ~/unicorn_ws/unicorn.sh`, or the laptop env), with low level running.

| Script | What | Input |
|---|---|---|
| `collect.py` | stationary GL-5 + Mid-360 snapshot -> .npz | live topics |
| `calibrate.py` | Mid-360 floor plane + GL-5 <-> Mid-360 scan matching (x, y, z, yaw) | snapshot .npz |
| `imu_calib.py` | IMU rotations: static gravity + gyro alignment, time offsets | static + hand-rotation bags |
| `time_calib.py` | GL-5 scan time offset (scan ICP yaw rate vs gyro), IMU offsets at 0.5 ms | rotation + static bags |

Bag recipe (2026-11-06): static 30 s on a flat floor; then lift the car and rotate by hand
(3 s still, yaw x5, pitch x5, roll x5, mixed 10 s, 3 s still). Topics:
/microstrain/imu/data /microstrain/imu/data_raw /livox/imu /vesc/sensors/imu/raw /vesc/sensors/imu /livox/lidar /scan /tf_static

Results are written by hand into `src/unicorn_bringup/config/sensors_tf.yaml` and `gl5.yaml`.
