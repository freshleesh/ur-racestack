# Latency from sensor to wheel: where it comes from in racestack

Question (2026-12-03): every node talks over ROS 2 (DDS over UDP, even inside one computer). Is that a latency
problem for racing, and should the stack leave ROS? Decision: **keep ROS**; split every node into a ROS-free core and
a thin ROS wrapper, and fix the scheduling of the driving path first.

Each number says whether it was **measured** (with where) or **estimated** (with how).

## 1. The budget

| Where the time goes | Size | Status, source |
|---|---|---|
| ROS 2 transport, one hop, small message (CycloneDDS, loopback-only config) | 0.03-0.05 ms p50 | measured: roboracer-agent-kit `skills/dds-benchmark` (Ryzen 8 cores, 2026-11-28) |
| ROS 2 transport, 1 MB message (a point cloud) | 0.3-0.8 ms p50, 2-11 ms p99 | measured: same |
| Fast DDS with 60 ROS processes | 85 ms p99 | measured: same (why racestack uses CycloneDDS) |
| **A timer-driven node on the path** | 0 to one period, half a period on average | **estimated** from the code (§2) |
| A heavy computation inside a callback (SLAM graph) | 0.5-1.4 s → ≤ 10 ms on a worker thread | measured: agent kit `skills/latency-budget` (fixed) |
| `ros2 bag record` of 16 topics in the full SLAM stack | 230-270 scans per run > 50 ms late (p99 80-113 ms), none without it | measured: `docs/slam/RESULTS.md` §8.11 |
| Livox Mid-360 2D slice (an early test only; **the car will use a 2D lidar**): stamped at the start of its 100 ms frame | the scan is ~102 ms old when SLAM sees it | measured: agent kit `skills/latency-budget` |
| Hokuyo header stamps | 28.18 ms late (uncorrected: localization error × 2) | measured: `docs/slam/REAL_CAR.md` |
| Command → wheel (VESC) | first motion 24-64 ms, 10-90 % rise 60-80 ms | measured on unicorn3: agent kit `skills/bench-test-safety` |
| Whole loop, identified from driving logs | 40-80 ms actuation delay | measured: `docs/next/RESULTS.md` |
| Sensor age at arrival (MicroStrain IMU, 200 Hz) | 1.0 ms p50, 8.2 ms p99 | measured on unicorn3: agent kit `skills/latency-budget` |
| WiFi power save on/off (only for the pit link, not the driving path) | ping max 39 ms → 3 ms | measured: agent kit `skills/wifi-low-latency` |

**Why it matters:** in the simulator, added actuation delay cut the completed runs of `next` (time trial, delay
estimator off, 60 runs each): 0 ms 60/60, 40 ms 57/60, 60 ms 50/60, 80 ms 33/60; with an opponent, 40 ms already
went from 60/60 to 49/60 (`docs/next/RESULTS.md`, round 4 delay A/B, measured). **What dominates:** the sensor (a 2D lidar at 40 Hz: 25 ms per turn, plus its stamp offset, 28.18 ms for the Hokuyo)
and the actuator (24-80 ms) are physics and drivers; of what the software adds, the timers below are the largest part, not ROS.

## 2. The driving path today: two paths

The controller reads the pose itself (`controller_manager` subscribes to `/car_state/odom`), so the state machine is
**not** between the pose and the steering. There are two paths (an earlier version of this page added them up; that
was wrong):

```
tracking  (pose -> steering):
  /scan, /vesc/odom --(event)--> slam_node --(event, at the odometry rate)--> /car_state/odom
     --> controller_manager (timer 50 Hz: ros/src/bin/controller_manager.rs LOOP_RATE)
     --> drive_gate         (timer 50 Hz: rate_hz default 50) --> /vesc/ackermann_cmd

decision  (obstacle seen -> new behavior):
  /scan --> detect --> tracking (20 Hz) --> state_machine (timer 80 Hz: unicorn-state-machine params `rate: 80`)
     --> /behavior_strategy --> controller_manager --> drive_gate
```

A timer-driven node reads the latest input when its timer fires, not when the input arrives: it adds a wait of 0 to
one period, half a period on average.

| Path | Timers on it | Added wait, average / worst (estimated) |
|---|---|---|
| tracking | controller 20 ms, gate 20 ms | **20 / 40 ms** |
| decision | state machine 12.5 ms, controller, gate (+ perception's own) | ≥ 26 / 53 ms |

The ROS transport on the tracking path (2-3 hops) is about 0.1 ms. **The timers cost about 100 times more than ROS.**
At 6 m/s, 20 ms is 12 cm of travel.

**Rates.** The state machine at 80 Hz recomputes 4 times per tracking update (20 Hz), and decisions change on a scale
of 100s of ms: run it once per tracking update instead (less CPU and no wait). A faster controller helps little: it
cannot use poses faster than the odometry delivers them, a hobby servo takes a pulse every 20 ms (typical; check the
VESC servo output), and the servo itself rises in 60-80 ms (measured). 100 Hz would save about 5 ms on average; running
the controller on each new pose removes the wait entirely, and **predicting the pose ahead by the identified actuation
delay (40-80 ms, `next` already estimates it online)** addresses the largest part.

## 3. What to change, in order

1. **Measure** (next step): in the simulator, stamp the scan that started a cycle and carry it to `/vesc/ackermann_cmd`
   (header stamps), and record each node's in → out time. This checks the 20 ms (tracking) estimate.
2. **Event-driven path**: controller and gate run when a new pose / command arrives, the state machine when a new
   tracking result arrives, not on their own timers. The controller predicts the pose ahead by the identified delay.
   Keep a timer only as a watchdog (the gate still stops the car when its input goes stale). Compare latency, lap time
   and stability against step 1.
3. **One process for the hot path** (if step 2 is not enough): the cores are already ROS-free crates, so one ROS node
   can call localization → planning → control → gate as plain function calls, with no transport between them, and
   publish the intermediate results for debugging and ur-pit at a lower rate. r2r has no rclcpp-style components or
   intra-process transport, so this composition is ours to write.
4. **Shared memory transport** (iceoryx, Zenoh SHM): only for large messages (point clouds) if they ever become a
   problem; it does nothing measurable for the small messages on the driving path.

## 4. Core / wrapper split

Already mostly true: `crates/` holds 21 crates (about 80 000 lines) with no ROS dependency; `ros/src/bin/` holds 55
nodes (12 700 lines, 230 on average) that wrap them with r2r. `unicorn-stack` runs the cores in one process on the
simulator, without ROS.

The rule for every node:
- **Core** (crate): takes inputs and the time as arguments, returns outputs. No clock reads, no threads, no ROS types,
  no parameter server, no topics. Deterministic, so the same code runs in the simulator, replays and benches.
- **Wrapper** (`ros/src/bin`): message conversion, QoS, parameters, threads, and *when* to call the core.

To clean up first (logic still in the wrapper): `slam_node` (948 lines), `state_machine` (787), `pitwall_bridge`
(702, to be replaced by ur-pit).
