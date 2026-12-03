# Motion prior evaluation (wheel slip corrections)

Step M1 of the state-estimation work: how much a simple correction of the wheel speed helps,
measured before any filter is built.

| script | what |
|---|---|
| `bag_to_npz.py` | ROS 2 bag → npz (IMU in `base_link` via `/tf_static`, `/vesc/odom`, `/vesc/sensors/core` current, commands, an optional reference localizer) |
| `wheel_slip_eval.py` | runs with ground truth (aligned npz: `erpm`, `imu_acc`, `lin_vel_b`, `gt10_*`): RTE over 1 / 2 / 4 s of the corrected wheel speed with the common gyro heading |
| `wheel_slip_vs_ref.py` | runs without ground truth: 1 s (or `--win`) window distance of the corrected wheel speed against a reference localizer's path |

Models (slip ratio `s`, `v_wheel = v_true · (1 + s)`):

- B0: no correction.
- B1: `s = k·a_x` (IMU longitudinal acceleration).
- B1s: `s = c0 + kp·a_x⁺ + kn·a_x⁻`.
- B1g: B1 only above `|a_x| > a0`.
- B2: `s = c0 + cp·I⁺ + cn·I⁻` (VESC motor current).
- B3: B1s and B2 together.

Coefficients are fitted on one set of runs and tested on the others (`--fit-suffix`, `--fit`, `--per-tire`).

Needs `numpy` and `rosbags`. Data paths are arguments; no data is in this repository.
