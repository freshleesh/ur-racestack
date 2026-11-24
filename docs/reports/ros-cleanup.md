# ROS layer clean-ups (2026-11-07)

Measured with `ros/run_scenario.py`, map `f_ot`, opponent at 0.6× raceline speed, 100 s, `mux:=simple_mux_node`.
"Before" is results/ros_scale/rust_0.6_*.json; "after" is results/cleanup_check/. The machine was under
heavy external load from another session's training jobs in both cases, so compare ranges, not single digits.

## 1. Idle wake-ups (`ros/src/lib.rs` `SPIN_IDLE`)

`spin_once` used a 1 ms timeout, so every node woke up about 1000 times/s even with nothing to do. The timeout is now 100 ms.
Subscriptions, timers, services and parameter events still end the wait immediately, so latency does not change.
The GP worker thread publishes on its own and does not depend on the spin loop.

| | before | after |
|---|---|---|
| total CPU, whole Rust stack | 60–70 % | 44–47 % |
| idle node CPU | 1.5–2 % each | 0.6–0.75 % (same as the C++ `static_transform_publisher`) |
| topic rates (behavior/odom/frenet 80, cmd 50, scan 40, obstacles 25 Hz) | nominal | unchanged |
| cmd gap p99 / max | 20.1–22 / 24–48 ms | 20.1–20.2 / 20.4–21.1 ms |
| first behaviour message | 3.3–3.9 s | 3.27 s |

## 2. Clean shutdown

`spin` (and the state machine's own loop) installs SIGINT/SIGTERM handlers that only set an atomic flag. The loop
then drops the pool and the node and exits with status 0. Before, `ros2 launch` reported every node as "process has
died [exit code -2]" on Ctrl-C. Now all 25 nodes report "process has finished cleanly". The only one still
reporting otherwise is ROS's own C++ `static_transform_publisher`.

## 3. `fixes` launch argument

`ros2 launch unicorn_nodes race_sim.launch.xml fixes:=none|recommended` loads `ros/config/fixes_<name>.yaml` into
every node through `set_parameters_from_file`. Node-specific params still take precedence. The default is `none`
(parity with the original). `recommended` is provisional until the integration flag matrix is in. I verified with
`ros2 param get` that GP_trajectory, planner_change and state_machine received `fixes_set=recommended` and their flags.

## 4. Message package rename `f110_msgs` → `ur_msgs`

Same fields; see docs/NODES.md for the interoperability consequence. Topic rates before and after are identical
(results/ur_msgs_check). After the rename, 1 of 5 runs at 0.6× hit the wall, against 0/8 at 0.6× before it (Python 0/4,
Rust 0/4). That is not a significant difference (Fisher p ≈ 0.38), and the fields are identical, so the rename cannot
change behaviour. But the ~10% inherited rate was measured at 0.7×, not 0.6×, so this does not prove the 0.6×
rates are equal. Pooled at 0.6×, the crash rate is 1/13.
