# unicorn-next on the real car

This page covers what `next` needs to run on a real F1TENTH / RoboRacer car:
- every number it uses, and how each one is obtained;
- a staged bring-up;
- what to log;
- how it holds up under real-car-style perturbations in the bench (§4).

The goal is that small real-world differences are absorbed by **measuring** the physical parameters, not by tuning. Only two knobs remain to choose by hand.

## 1. Parameter audit

Every number `next` uses is in one of three classes:
- **(a) measured physical**: a property of this car, measured once with a calibration procedure (§2);
- **(b) knob**: a choice of risk and margin, the only things to tune;
- **(c) derived**: computed from (a) and (b), or a fixed numerical or design constant with its rationale. Constants in (c) are never tuned per car or per track.

### (a) Measured physical

| Parameter | Where | Sim value | Procedure (§2) |
|---|---|---|---|
| tyre friction `mu` | `VehicleParams.mu` | 1.0489 | §2.1 skidpad / ramp-steer |
| cornering stiffness `c_sf`, `c_sr` (or the understeer gradient they imply) | `VehicleParams` | 4.718, 5.4562 | §2.2 ramp-steer (fits K) |
| `lf`, `lr`, CoG height `h`, mass `m`, yaw inertia `i` | `VehicleParams` | 0.15875, 0.17145, 0.074, 3.47, 0.04712 | §2.3 tape and scales; `h` by tilt |
| steering limit `s_max` and servo rate `sv_max` | `VehicleParams` | 0.4189 rad, 3.2 rad/s | §2.4 servo sweep |
| max acceleration `a_max`, reverse limit `v_min`, top speed `v_max` | `VehicleParams` | 9.51 m/s², −5, 20 | §2.5 straight-line runs |
| speed-loop gains `kp_acc`, `kp_brake` [1/s] | spec `kp_acc` / `kp_brake` (default: the sim's law `10·a_max/v_max`, `10·a_max/|v_min|`) | 4.76, 19.0 | §2.5 speed steps, first-order fit |
| actuation delay | **identified online** (`delay_s` metric, 1–4 periods, starts at the 40 ms safe default); spec `delay_id` (`false`: fixed at 1 period, 20 ms) | 20 ms | §2.6 check only |
| steering offset (servo trim) | VESC `steering_angle_to_servo_offset` (hardware, not in `next`) | 0 | §2.7 straight-line yaw rate |
| car width and length | `VehicleParams.width` / `length` | 0.2032, 0.58 | tape, including the bumpers |
| lidar position `laser_x` (and yaw) | `SlotCtx.laser_x` (ROS node: 0.27) | 0.27 m | §2.8 tape plus scan-to-map yaw check |
| lidar range noise | `filter::RANGE_NOISE` | 0.01 m | §2.9 static scan σ |
| localization σ `loc_sigma` | spec `loc_sigma` | 0.05 m | §2.10 particle-filter scatter and wall residuals |
| control period `dt` | `SlotCtx.dt` | 0.02 s | the node's timer |
| prior map and its resolution | map yaml | 0.05 m | the SLAM map the localizer uses |

### (b) Knobs (2)

| Knob | Default | Meaning |
|---|---|---|
| `aggressiveness` | 0.6 | fraction of the friction circle (`a = α·μ·g`) and of the yaw-stability limit under braking (`v² ≤ α·v_crit²`) the plan uses |
| `margin` | 0.2 m | clearance kept from walls, static objects and other cars (beyond the physical tolerance) |

The stack this replaces has 195 tuning parameters (`docs/next/STACK_PARAMS.md`).

**Operational limit (not a knob):** `v_cap` [m/s] caps the speed profile during the speed-capped bring-up stage (§3). It does not touch the speed-loop model.

### (c) Derived and fixed constants

**Derived from (a) and (b)** (`physics::Derived`):
- **Acceleration and braking:** `a_tot = α·μ·g` and `a_brake = min(a_tot, a_max)`; at speed the braking is limited by the load-transfer yaw-stability bound (`Physical::brake_limit`).
- **Car body and clearances:** car half sizes; collision-body extents `front = max(length/2, laser_x + wheelbase/2)`; the 7 footprint discs; wall clearance `half_w + margin`.
- **Planning horizon:** the time to brake from the track's top speed at `a_brake`, plus the delay.
- **Look-ahead:** time `s_max/sv_max + delay`, minimum two wheelbases; the line sampling step is half a wheelbase.
- **Steering feed-forward:** the understeer gradient and the friction clamp `μg/v²` on the commanded curvature.
- **Physical tolerance:** `2·RANGE_NOISE + ½·map cell`. The crawl speed past a blocked static object is `√(2·a_brake·(margin − tol))`.
- **Wall association:** a scan return within `2·cell + 2·RANGE_NOISE + 2·loc_sigma` of a mapped wall is the wall.
- **Opponent prediction:** spread growing as `2·√vd_var·t` (cap 0.5 m); the 2σ-low speed for RSS.

**Fixed design and numerical constants** (rationale in DESIGN.md):
- **Planner and filter resolution:**
  - lattice: 40 time steps over the horizon;
  - filter: rollout budget 56 per tick;
  - delay search: 1–4 periods (`MAX_DELAY`), 1 s forgetting window, central 80 % range for robust certification.
- **Prediction:** sampling `PATH_STEP` = 0.25 m.
- **Occlusion shadow:** one car length deep, the largest object class.
- **Static-point persistence** (`world::Persist`):
  - a point must appear in 3 consecutive scans, within 0.1 m cells (±1 cell, about 2√2·σ_loc);
  - a point near a detection the tracker calls moving must also have been there 0.2 s ago (`STATIC_SPAN`). That makes anything slower than about 1 m/s static.
- **Safe default delay:** 40 ms, used until the estimate settles.
- **Isolated-return rejection** (round 11): a non-wall return counts only if an adjacent beam is within 0.2 m of its range (`NEIGHBOUR_DR`). A real object of the smallest size, 0.2 m, covers ≥ 4 beams at 0.25° within 10 m.
  - **Check on the car:** with a scanner of coarser resolution, the smallest object must still cover 2 beams at the longest range that matters, i.e. `0.2 m / (range · Δθ) ≥ 2`.
- **Stuck escape** (round 11; gated in round 12): stopped with no feasible plan for 1 s → reverse straight at 0.5 m/s. The 1 s matches the filter's own deadlock timer. Limits and gating are in §1.1.

None of these was tuned per track. They were set once, from the rationale given, and kept fixed across all evaluations.

### 1.1 Reversing (the blind rear sector)

The scanner covers about 270° forward, so the car never sees directly behind it. `next` reverses only to escape a stuck pose (nose-in behind an object, no feasible plan), and only under all of the following.

**Known-free rear.** Every point of the body (centre line and both side edges) along a straight reverse of `REVERSE_MAX` = 0.5 m must lie in known-free space, which means either:
- swept by the car's own body in the last 5 s (no static object can be where the car was), or
- in a 0.1 m cell that a beam passed through in the last 3 s, within 3 m of the scanner (`World::free_near`).

**Obstacles behind.** These are checked by the filter's rollout:
- the prior map's walls;
- remembered static points of the last 3 s that the current scan cannot see (`world::REAR_SPAN`).

**No tracked car behind** within `v²/(2·a_brake) + 0.5 m + car length` along the track.

**Hard caps:**
- at most 0.5 m reversed per stuck event and at most 3 attempts; after that the car stays stopped;
- the event ends only after two car lengths of forward progress;
- never without the safety filter, which certifies each reverse command like any other;
- the filter's own deadlock escape is the same straight reverse under the same gate.

**Operational switch `reverse_escape`** (spec, default on). It is an operational limit like `v_cap`, not a tuning knob.
- **Stage 3** starts with `"reverse_escape": false`.
- After 10 clean static-box runs at the lowest `v_cap`, turn it on and watch the `REVERSE` mode in the state strip.

**What the gate costs.** The gate refuses to back into space the car has not seen. That is the intended trade.

Bench static (f + map_test, seeds 6000–6019):

| build | completed | timeouts | obstacle crashes |
|---|---|---|---|
| r33 (ungated escape) | 21/40 | 13 | 6 |
| r39 (gated escape) | 14/40 | 20 | 6 |
| r39, `reverse_escape: false` | 14/40 | 21 | 5 |

- **Why the gated escape recovers so little:** the first reverse usually passes the gate, but after it the car replans, creeps forward and is stuck again. The space behind the new pose is neither swept by the body nor seen by a beam, because the scanner never sees the car's own rear flanks.
- **Held-out, r33 → r39** (n = 440):
  - completed 386 → 387;
  - static 19 → 17;
  - h2h cells unchanged;
  - opp 0.9 passes 22 → 15 (under investigation with the pass-cost metric).
- **The real fix for nose-in arrivals is planning:** a local swerve, so the car does not arrive nose-in in the first place.

### 1.2 Odometry input contract

`next` reads one `Odom` per control tick (the ROS node maps it from the localizer's `nav_msgs/Odometry`):

| field | meaning | frame | used for | tolerated (bench rcs) |
|---|---|---|---|---|
| `stamp` | time the pose was valid | same clock as the scan | scan-time back-propagation (`odom.stamp − scan.stamp`, ≤ 0.2 s) | skew 50 ms, pose lag 40 ms |
| `x`, `y` | position of the car's reference point: the centre of gravity, as in the single-track vehicle model whose sideslip β is defined there. The scanner is `laser_x` ahead of it. A localizer reporting the rear axle or `base_link` elsewhere must be shifted by the measured offset | map frame of the prior map | planning, world model, filter | white 5 cm, jumps 7.5–15 cm at 0.1 Hz |
| `yaw` | heading | map frame | the same | white 1° |
| `vx` | forward speed of the reference point | body frame | speed estimate, speed loop, delay identification, rollouts | not stressed (wheel or EKF speed) |
| `vy` | lateral velocity of the reference point | body frame | the sideslip at the start of the safety filter's rollouts (`β = atan2(vy, vx)`) | **must be a real estimate** (see below) |
| `yaw_rate` | yaw rate | body = map, z axis | delay identification, sideslip model, back-propagation, rollouts | not stressed (IMU) |

**Lateral velocity is a contract item.** The safety filter starts its rollouts from the sideslip `β = atan2(vy, vx)`. A wrong `vy` makes it mispredict the car's path:
- a localizer's pose-differenced `vy` reached −0.5 to −0.7 m/s at 4–5 m/s in corners (slam_node, measured by slam-rs2), a phantom 7° sideslip that preceded wall hits;
- the live ROS sim publishes `vy = 0`.

**Held-out, n = 440 per row** (bench odometry: true `vy`; σ 0.2 m/s noise plus 0.3 m/s bias in corners; or `vy` = 0):

| `vy` | completed | walls | obstacle crashes | tt lap |
|---|---|---|---|---|
| true | 384 | 0 | 4 | 27.72 s |
| noisy + biased | 389 | 2 | 17 | 29.14 s |
| reported 0 | 397 | 1 | 0 | 29.09 s |

**Alternatives tried, round 12:** none removes the dependence without breaking the wall gate.

| alternative | result |
|---|---|
| sideslip from a steady-state single-track model (vy ignored) | 3 walls, tt 29.1 s, with true `vy` |
| a dynamic sideslip observer | 9 walls |
| a physical bound on β | too loose: a phantom 7° is within tyre limits; identical to raw |
| the reported β clamped to within 0.06 rad of the model | 6 walls with true `vy` |

**Requirement for the car:**
- `vy` must be a filtered estimate of the true lateral velocity, from an EKF fusing IMU lateral acceleration and yaw rate with wheel odometry. It must not be a differenced pose.
- At bring-up stage 1 (rosbag replay), compare the published `vy` with the kinematic sideslip `lr·r` in steady corners. A mean difference above about 0.1 m/s means the estimate is not good enough.
- **Never publish a constant 0 for `vy` on the car:** it costs about 1.4 s per lap and 1 wall in 440 runs.

**Speed (`vx`) scale.**
- On the car a VESC regulates its own ERPM. A wrong ERPM-to-speed gain then shifts the true speed by the same scale (VESC +3 %: about 3 % off) and does not amplify it.
- A localizer or EKF that re-publishes a speed differing from what the speed loop regulates does amplify it: a +3 % reading gave 29 walls in 440 bench runs.
- **Requirement:** `vx` must be the same quantity the speed loop regulates (the VESC's own speed), or measured within 1 %.
- The ERPM gain is calibrated in §2.5. The plan-capped speed command that removes the amplification is held pending the pass-abort work (RESULTS.md, round 12).

**Other fields' contract:**
- `stamp` must be the measurement time of the pose, on the scan's clock: the header stamp, not the time of receipt.
- `yaw_rate` is best taken directly from the IMU, not differenced from the localizer's yaw.

## 2. Calibration procedures

Do these once per car, and again after a tyre change or a floor change (μ). Each takes minutes with a rosbag recorder running. The analysis is a fit to logged `/odom`, `/imu` and `/drive`.

### 2.1 Friction μ
**Steady-state circle test (skidpad):** drive circles of a known radius R (tape on the floor), raising the speed until the car no longer holds the circle, i.e. the yaw rate stops tracking `v/R`. Then `μ ≈ v_max²/(g·R)`. Use the lowest of three runs, in each direction.

**Cross-check:** a ramp-steer at constant speed, where the peak lateral acceleration `a_y = v·r` gives `μ ≈ a_y,max/g`.

`next` uses μ only through `α·μ·g`, so an error in μ acts like a change in aggressiveness. The bench μ ± 30 % cells (§4) show the cost of getting it wrong.

### 2.2 Understeer gradient
Ramp-steer at 2–3 constant speeds, logging the steering command δ, the yaw rate r and v. Fit `δ = L·r/v + K·a_y` for K by least squares. Then set `c_sf` and `c_sr` so that `(1/c_sf − 1/c_sr)/(μ g) = K`, keeping the sim's ratio if only K is identifiable.

### 2.3 Geometry and mass
- **Wheelbase and CoG position:** put a scale under each axle, then `lr = L·F_f/(F_f + F_r)`.
- **CoG height h:** tilt method (lift one axle by a known height and re-weigh).
- **Yaw inertia i:** bifilar pendulum, or keep the sim value scaled by `m·(L/2)²`.

### 2.4 Steering limit and servo rate
- **`s_max`:** command full lock and measure the wheel angle, or `atan(L/R_min)` from the minimum turning circle.
- **`sv_max`:** step the steering command from −lock to +lock and time the wheel motion (video at 240 fps, or the servo position if the servo reports it).

### 2.5 Longitudinal: a_max, braking and speed loop

**ERPM gain (speed scale).** Drive 3 laps at a fixed speed command and compare the VESC speed with the localizer's track length per lap time. Correct `speed_to_erpm_gain` until they agree within 1 %. A +3 % error is the bench's "VESC +3 %" cell (RESULTS.md, round 12).

**Live check of the speed loop.** In the sim, slam-rs2 fitted kp_acc 4.15–4.35 and kp_brake 16.9–20.3 1/s from bags, matching the model. Repeat that fit on the car's bags at stage 2.

**Calibration item, not identified online.** Round 11 tried online identification of an extra speed-response lag, in the manner of the delay. It identified the lag correctly in the bench, but it did not improve the motor-lag cell beyond noise and it regressed the pose-lag cell (RESULTS.md, round 11). So it was reverted. The measured `kp_acc` / `kp_brake` from the procedure below are what the filter's rollouts use.
- **Speed loop:** on a straight, step the speed command 0 → 3 → 5 → 2 → 0 m/s and log the wheel odometry speed. For each step, fit a first-order response `v̇ = kp·(v_cmd − v)`, saturated at `a_max`, separately for acceleration and braking. Set the spec `kp_acc` and `kp_brake`.
- **Saturation limits:** `a_max` is the saturation seen on large steps. Max braking is the plateau deceleration of a full-brake step; it must not exceed what the plan assumes (`a_brake`), or `aggressiveness` must come down.
- **Why it matters:** the safety filter's rollouts use this loop. A real VESC loop that is slower than modelled makes the filter's braking predictions optimistic. The bench motor-lag cell (§4) quantifies this.

### 2.6 Actuation delay (check only)
The delay is identified online from the yaw-rate prediction error (1–4 control periods). The `delay_s` metric streams the estimate. During the shadow and speed-capped stages, check that `delay_s` settles within the first second and stays put.

**Cross-check offline:** cross-correlate the steering command with the measured yaw rate in a slalom.

The estimate, not a hand setting, is what the planner and filter use. With the identification on, it starts at the 40 ms safe default (2 periods). `delay_id:false` pins it to one control period, 20 ms (`filter.rs`, `reset` / `set_delay_id`), not to the 40 ms default.

**Isaac simulator finding (2026-11-15).** When the driver's odometry carries the true (gyro) yaw rate, the identification sits at its largest candidate, 80 ms, 46-95 % of the driving time (17 runs): the true yaw rate lags the commanded-steering yaw rate by ~64 ms in the simulator (56-86 ms, cross-correlation), and the identification keeps the delay whose one-period prediction fits best. With `/vesc/odom`'s commanded-steering yaw rate it stays at 20 ms. With 80 ms the car takes the three tightest corners closer to the wall: corner passes within 5 cm of the wall 66 of 214 with the identification on vs 0 of 60 with it off (`zoo_driver:=next+delay_id=false`), laps 15.3-15.7 s vs 13.7-14.7 s. Details: `/mnt/ext/ryu2/research/racing-2d-localization/results/2026-11-15-real-car-config-in-sim/run.md`. On the car, log `delay_s` and compare `delay_id` on and off in the first live runs: the real steering lags its command too, and `slam_real_car.yaml` gives the driver the gyro yaw rate.

### 2.7 Steering offset
Drive straight at 2 m/s with a zero steering command, and read the mean yaw rate from the IMU.
- **Correction:** `δ_offset = L·r̄/v`.
- **Fix:** correct it in the VESC servo offset, the standard F1TENTH trim, and repeat until |δ_offset| < 0.3°.

An uncorrected 2° offset is one of the bench cells (§4).

### 2.8 Lidar pose
- **`laser_x`:** tape from the rear-axle reference point to the scanner centre.
- **Yaw:** with the car parked in a mapped corridor, overlay the scan on the map in the pose the localizer reports. A yaw error shows as walls that diverge with range. Correct the static transform until the residual is flat.

### 2.9 Range noise
Park in front of a flat wall at 1, 3 and 6 m. The standard deviation of 200 scans on the wall beams is `RANGE_NOISE`; use the largest. The Hokuyo UST-10LX datasheet says ±40 mm accuracy, but the noise seen in practice is about 10 mm.

### 2.10 Localization σ
Two measurements; take the larger:
- **Parked:** park at several places on the track and record the localizer pose for 30 s. The scatter σ is the pose standard deviation.
- **Driving:** at speed, take the residual of scan endpoints against the map's distance field (the median absolute residual × 1.48).

Set the spec `loc_sigma`. It widens the band around mapped walls inside which returns count as wall, so walls seen through a noisy pose do not become obstacles.

## 3. Staged bring-up

Each stage passes only if its criteria hold. Otherwise go back one stage and fix the cause, not a knob.

1. **Rosbag replay (no car motion).**
   - Record a manual lap with `/scan`, `/odom` (localizer), `/imu`, `/drive` and `/tf`.
   - Play it into the `next` node (`ros/src/bin/zoo_driver.rs`), with commands going nowhere.
   - Check:
     - the mode strip stays `RACE` on a clear track (no `CRAWL` or `PASS_*` without an object);
     - the static-point count is 0 away from real objects;
     - `filter_amount` is 0 away from walls;
     - `scan_age_s` and `odom_age_s` < 50 ms;
     - the planned path stays inside the corridor overlay in the viewer.
   - Repeat with a box placed on the track.
2. **Shadow mode.**
   - A human drives (teleop) while `next` runs live and publishes on a shadow topic; the `drive_gate` passes only the teleop command.
   - Compare `next`'s speed and steering with the human's in corners, as a sanity check, not a target.
   - Check that the filter flags (`FILTER`) when the human drives deliberately close to a wall.
   - Check that `delay_s` settles.
3. **Speed-capped autonomy.**
   - `next` drives with `"v_cap": 2.0`, then 3.0 and 4.0, with a human on the dead-man switch, and `"reverse_escape": false` until the static-box runs are clean (§1.1).
   - At each cap, run 5 clean laps, then 5 laps with a parked box, then with a slow-driven second car.
   - Check:
     - no wall contact;
     - the lap-time spread is under 3 %;
     - filter interventions are rare and explained in the log.
   - Re-measure the speed loop (§2.5) at the higher speeds if the response looks different.
4. **Full speed.**
   - Remove `v_cap` and start at `aggressiveness` 0.4. Raise it to 0.6 only after 10 clean laps.
   - `aggressiveness` and `margin` are the only things to change. A problem that seems to need anything else means a measurement in §2 is wrong.

## 4. Bench real-car stress suite (`rcs`)

`zoo/next/run_rcs.sh BIN OUT` runs one batch per perturbation cell, with the same knobs everywhere:
- **Setup:** tracks `f` and `map_test`; scenarios tt, opp0.6 and static; 10 seeds from 6000, held out from all tuning.
- **Drivers:** `next`, the stack (`unicorn`) and `mppi`.
- **What is perturbed:** only the simulated car. The drivers keep the nominal vehicle parameters, as on a car that has not been re-calibrated.

The perturbations are the bench options `--rcs key=value,...`, `--cmd-delay-ms`, `--cmd-delay-jitter-ms`, `--scan-skew-ms` and `--mu`:

| Cell | Perturbation |
|---|---|
| `pose_noise` | white Gaussian pose noise, 5 cm / 1° per control tick (harsher than a real localizer, which is correlated in time; `pose_tau_ms` gives correlated noise) |
| `pose_jump` | relocalization jumps of 7.5–15 cm at 0.1 Hz, decaying over 1 s |
| `pose_lag` | pose 40 ms old |
| `delay_jitter` | actuation delay 40–80 ms, uniform per command, in order |
| `skew` | scan 50 ms older than the pose |
| `mu_m30`, `mu_p30` | μ −30 %, +30 % (drivers not told) |
| `steer_off` | +2° steering offset |
| `servo_rate` | servo at half the nominal slew rate |
| `motor_lag` | a first-order 150 ms lag on the applied speed command, on top of the sim's speed loop |
| `lidar` | 5 % of beams dropped, 1 % random false short returns |
| `det10hz` | scan (and so detections and static points) at 10 Hz |
| `combined` | all of the above at once, with μ −30 % |

Results: `RESULTS.md`, "Real-car stress suite" (final round-11 build). Over the 13 perturbed cells, completed:
- `next`: 594/780 (0.76; round 10: 563);
- the stack: 528 (0.68);
- mppi: 483 (0.62).

Combined, uncalibrated: 11/60, 0/60 and 1/60.

**What this means for bring-up:**
- **Calibrate before speed.** No driver survives all errors at once.
- **The cells that cost `next` the most** are the speed-loop lag, delay jitter and pose lag. False lidar returns were fixed in round 11. The speed loop (§2.5) and the delay (§2.6) are measured, not tuned, and stage 3 (speed-capped) is where to confirm them.
- **Localization noise of 5 cm / 1°, 10 Hz detection and lidar noise are absorbed:** 51/60, 52/60 and 46/60 completed, against 52/60 nominal, with 0 caused contacts.
- **Stage 3 should include static boxes at `v_cap`**, first with `reverse_escape` off (§1.1).

## 5. What to log on the car

- **Topics:** `/scan`, `/odom` (localizer pose and twist), `/imu`, `/drive` (`next`'s output and the gate's output), `/tf`, the VESC state (erpm, current, servo).
- **Per-message ages:** `scan_age_s` and `odom_age_s` at the time of use (the ROS node logs them).
- **The `.urtel` recording from the node:**
  - mode strip; plan, prediction and backup trajectories;
  - `Metrics`: `filter_amount`, `delay_s`, `gap_to_opp_m`, `plan_arrival_s`;
  - events: `filter` override starts, laps, crashes.
- **Calibration values:** the run's parameters (μ, kp, loc_sigma, laser_x, map) in the log header, so any replay is reproducible.
