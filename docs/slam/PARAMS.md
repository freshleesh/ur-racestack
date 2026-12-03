# unicorn-slam: parameters

Every option the stack's `mapping_2d.lua` / `localization_2d.lua` sets or relies on, with its
class, as PLAN.md §4 asks:

- **measured**: a property of the sensor or the car, read from a message, TF or the datasheet;
- **derived**: computed from measured values or from another parameter;
- **fixed**: a constant with its rationale (unchanged Cartographer defaults are fixed constants);
- **knob**: a choice a person makes. Target ≤ 3 for mapping and localization together.

Where the code holds the value: `LocalOptions::stack_mapping()` / `stack_localization()`
(`crates/unicorn-slam/src/local.rs`), `PoseGraphOptions::stack_*()` (`graph/pose_graph.rs`),
`RelocalizationOptions::default()` (`localization.rs`).

## Front end (local SLAM)

| option | value | class | rationale / source |
|---|---|---|---|
| lidar → tracking-frame pose | from TF (`base_link`→`laser`) | measured | car URDF / static TF |
| per-beam time | `LaserScan.time_increment` | measured | used for unwarping; 0 means none (the CARMEN logs) |
| `min_range` | 0.12 m | measured | closest car body point seen by the lidar (stack value) |
| `max_range` | 50 m | measured | upper bound; ranges outside `[range_min, range_max]` of the message are dropped first, as cartographer_ros does |
| `missing_data_ray_length` | 5 m | fixed | Cartographer default; only rays beyond `max_range` but within `range_max` produce misses |
| `voxel_filter_size` | 0.025 m | derived | half the grid resolution |
| adaptive voxel filter | 0.5 m, 200 points, 50 m | fixed | Cartographer defaults: the compute budget (~200 points per match) |
| scans per match | 1 (whole scan, every beam unwarped) | derived | equals the stack's 10 subdivisions × 10 accumulated |
| real-time CSM window | ±0.1 m, ±20° | fixed | Cartographer defaults |
| real-time CSM penalties | 0.1, 0.1 | fixed | Cartographer defaults |
| nonlinear weights (mapping) | occupied 1, translation 10, rotation 40 | fixed | Cartographer defaults |
| nonlinear rotation weight (localization) | 0.1 | fixed | stack `localization_2d.lua` |
| **rotation prior anchor** | prediction (gyro/odometry) | derived (measured choice) | RESULTS §8.2: Cartographer anchors it at the CSM result; on smooth walls this discards the gyro |
| **use_odometry** | true when an odometry topic exists | measured | sensor availability; RESULTS §8.1 (the stack runs `false`) |
| `pose_queue_duration` | 1 ms | fixed | Cartographer default (velocity from the last two poses) |
| motion filter | 5 s, 0.2 m, 0.1° | fixed | stack values (0.1° makes almost every scan a node) |
| submap size | 90 range data | fixed | Cartographer default |
| grid resolution | 0.05 m | derived | ≥ 3σ of the lidar range noise (σ ≈ 0.015 m) and the stack's map resolution |
| hit / miss probability | 0.55 / 0.49 | fixed | Cartographer defaults |
| gravity alignment (`LocalOptions::gravity`) | off (identity) | fixed | 2026-11-16 port of Cartographer's `ImuTracker` gravity estimate (`imu_tracker.rs`); when on: `imu_gravity_time_constant` 10 s, `min_z` / `max_z` −0.8 / 2 m (Cartographer and stack values; the scan plane is z = 0). slam_node `gravity_alignment`, bench `UR_SLAM_GRAVITY=1`. Off because it changed the gl5 map/localization results by ≤ 0.2 cm (RESULTS §9) |

## Sensor noise (measured)

| quantity | sim profile (`real`) | on the car | used where |
|---|---|---|---|
| lidar range σ | 0.015 m | UST-10LX datasheet / a static log | grid resolution (derived, above) |
| wheel-odometry speed σ | 0.05 m/s | VESC log vs lidar | not in the matcher weights (below) |
| wheel-odometry scale error | U(±3 %) | calibration drive | proposed: along-track covariance export (RESULTS §9) |
| gyro σ / bias | 0.005 rad/s / U(±0.01 rad/s) | static IMU log | not in the matcher weights (below) |

The front end keeps Cartographer's fixed prior weights (translation 10, rotation 40 / 0.1) rather
than weights computed from these σ. Making them σ-derived needs the predicted pose's covariance
(an EKF-style front end that propagates uncertainty between scans), which the Cartographer
design does not have; a weight from the per-interval σ alone (mm over 25 ms) would make the
prior absurdly strong. The two measured changes that use these sensors (odometry in the
extrapolator, rotation prior anchored at the gyro prediction) change *what* the prior is anchored
to, not its weight (RESULTS §8.1).

## Back end (pose graph)

| option | mapping | localization | class | rationale |
|---|---|---|---|---|
| `optimize_every_n_nodes` | 100 | 3 | fixed | stack values |
| constraint `sampling_ratio` | 0.3 | 0.3 | fixed | stack value |
| `max_constraint_distance` | 15 m | 15 m | fixed | Cartographer default (≈ useful lidar range indoors); measured from the submap origin, so localization on a ROS-map `.yaml` (one submap at the map origin) does not apply it to the frozen map (`ros_map_distance_gate` false; true = the old behaviour, RESULTS §8.14) |
| `min_score` | 0.6 | 0.6 | fixed | stack value |
| fast CSM window | 1.5 m, ±30° | 2 m, ±30° | fixed | stack values |
| branch-and-bound depth | 7 | 7 | fixed | Cartographer default (coarsest cell 3.2 m) |
| loop-closure weights | 1.1e4 / 1e5, Huber 10 | same | fixed | Cartographer defaults |
| intra-submap weights | 5e2 / 1.6e3 | same | fixed | Cartographer defaults |
| local-SLAM consecutive weights | 1e5 / 1e5 | same | fixed | Cartographer defaults |
| odometry weights in the graph | 0 | 0 | fixed | stack value (wheel slip) |
| `global_sampling_ratio` | 0 | 0 | fixed | stack value; replaced by the relocalizer below |
| `pure_localization_trimmer` | — | 3 submaps | fixed | stack value |
| solver iterations | 50 (final 200) | 50 | fixed | Cartographer defaults |
| graph thread | worker (slam_node `threaded_graph` true); inline in slam-bench (`UR_SLAM_THREADED=1` for the worker) | worker | fixed | as Cartographer's background thread pool: the scan callback never waits for constraint search or optimization (RESULTS §9); the worker adds nodes in order, so the final map equals the inline one |
| map file (mapping output) | `.pbstream` (submaps + global poses, nodes, constraints) and `.pgm/.yaml` | — | fixed | Cartographer's format, written by `io/pbstream.rs`; localize on the `.pbstream` (one probability submap per finished submap, as for a Cartographer map) |

## Relocalization (new, localization only)

| option | value | class | rationale |
|---|---|---|---|
| lost score | 0.25 | derived | midpoint between the measured score distributions: localized p1 0.372, lost p95 0.124 (RESULTS §4) |
| lost duration | 10 scans | fixed | 0.25 s at 40 Hz: one or two bad scans (occlusion) must not trigger a search |
| accept score | 0.6 | derived | = constraint `min_score` |
| distinct alternative | ≥ 1 m or ≥ 30° | derived | = the localization search window (2 m) / 2 and its angular window |
| **ambiguity margin** | 0.05 | **knob** | how much better the best match must be than the best distinct alternative |
| retry interval | 40 scans | fixed | 1 s: one full-map search costs 0.26–0.67 s on one core |
| confirm / agree distance | 0.5 m, 10° | derived | the divergence threshold used in all results: a search this close to the current estimate is the same hypothesis and is applied as a correction at once (`apply_close`, RESULTS §8.8; before, it was only confirmed and discarded); a search farther away needs a second search this close to the first (carried forward) to be applied (RESULTS §8.4) |
| relocalization refinement | constraint-builder nonlinear options (occupied 20, translation 10, rotation 1, 10 iterations) | Cartographer | the accepted branch-and-bound pose is refined against its submap before use, as `constraint_builder_2d.cc` refines a fast-CSM match; the raw search pose is only as fine as its grid and angular step (+0.4…+2.7° yaw offsets measured live, RESULTS §8.8) |
| second search delay | 10 scans | derived | = lost duration |

## Other constants

| option | value | class | rationale |
|---|---|---|---|
| odometry jump guard | 30 m/s | fixed | ~3× the car's top speed: a wheel odometry step implying more is a reset/teleport of the source; the odometry history restarts (RESULTS §5) |
| output extrapolation | per odometry message | derived | `/slam/odom` and `/tracked_pose` at the odometry rate, as cartographer_ros's own extrapolator |

## Pose covariance (localization output, measured)

`/tracked_pose/cov` and `pose.covariance` of the Odometry output (RESULTS §8.7):
Σ_xy = s²·(N·JᵀJ)⁻¹ (Gauss-Newton covariance of the frozen-map scan match at the solution, s² =
mean squared residual) + σ_floor²·I + (σ_scale·d_unobs)²·uuᵀ (u = heading, d_unobs = distance
driven since the map last observed the along-track direction, i.e. since the along-track
information uᵀJᵀJu exceeded the translation prior weight²; a frozen-map match on a degenerate
straight does not reset it). σ_yaw² = s²/(N·JᵀJ_θθ).

| parameter | value | class | how it was measured |
|---|---|---|---|
| `position_floor_sigma` σ_floor | 0.035 m | measured | Without it the Hessian covariance is ~30× too small laterally (sim: lateral σ 2–3 mm vs lateral error rms 7 cm; NEES 51 instead of 2): it does not see the map discretization (5 cm), map-vs-world mismatch or correlated beam errors. Fitted on the 12 calibration runs (`sim_hold`, f, v0.5/0.8/1.0, seeds 1–4: overall mean NEES 1.86, 11.9 % outside 2σ) from {0.03, 0.035, 0.04, 0.045, 0.05, 0.07, 0.1} m with Hessian scale 1 (scales 10 and 100 were over-conservative everywhere); validated on 30 held-out runs (RESULTS §8.7). On the car: refit from a bag with a reference (loop-closure consistency or Cartographer offline), REAL_CAR.md. |
| `odom_scale_sigma` σ_scale | 0.017 | measured (sim truth) | The simulator draws the odometry scale error uniformly in ±3 % → σ = 0.03/√3. On the car: calibration run (REAL_CAR.md: drive a known-length lap, compare odometry distance; σ_scale = spread of the per-lap ratio over ≥ 3 laps, plus its uncorrected bias). The sim along-track NEES is insensitive to it (0.017 vs 0.03: < 0.05 change), because the map observes the along-track direction most of the lap. |

These are not knobs: both are measured noise levels, refit per sensor/map, not tuned for a result.

**Online odometry scale from the map** (`odom_scale_from_map`, default on, RESULTS §8.10): the
scale is (map along-track distance) / (signed forward odometry distance), summed over windows
between two scans where the frozen map observes the along-track direction (the same test that
resets d_unobs). Derived constants, no knob:

| constant | value | derivation |
|---|---|---|
| minimum window | 3·√2·2·σ_floor / σ_scale ≈ 12 m | the two endpoint errors (each ≈ 2 σ_floor) must be below a third of the scale uncertainty over the window |
| bound | 1 ± 4 σ_scale (0.932–1.068) | a scale beyond 4σ of the measured spread is an estimation failure, not the car |
| odometry distance | signed forward increment | summing \|Δ\| adds standstill speed noise as distance (first window 0.88 instead of 0.97; RESULTS §8.10) |

On the car with a calibrated scale (REAL_CAR.md), it then tracks the remaining error (tyre wear,
pressure).

| parameter | value | class | how it was measured |
|---|---|---|---|
| `odom_scale_residual_sigma` | 0.005 | measured | residual of the map-derived scale estimate on the held-out runs (|estimate × injected − 1|: mean 0.0034–0.0046, max 0.0062). Once the estimate has data, the covariance's along-track growth uses max(this, √2·2σ_floor / sampled distance) instead of `odom_scale_sigma` (RESULTS §8.12). On the car: refit from the spread of the per-window ratios after calibration. |
| along-track gate | 3σ_along, young trajectories only | derived | a frozen-map constraint moving a node > 3σ_along along the track is rejected from a relocalization restart until one scale window (≈ 12 m) has been driven and the map has observed the along-track direction since (RESULTS §8.12). 3σ is the 99.7 % gate of the validated covariance; no tuned value. |
σ_floor was fitted (seeds 1–4) before the relocalization fix of RESULTS §8.8 and kept: with the
fix the errors are smaller and the covariance is conservative (held-out NEES 1.1–1.7, §8.8).
A relocalization correction does not reset d_unobs (it does not observe the along-track
direction either); an external initial pose does.

## Real-car options (off in the simulator)

From the offline evaluation on the real car's recordings (2026-11-11, 38 runs; results
`2026-11-14-real-car-config`, REAL_CAR.md). `ros/config/slam_real_car.yaml` sets them; every
default keeps the simulator behaviour. Code: `LocalizerOptions::{odom_speed_only, slip_gate,
carry_velocity}` (`localization.rs`), the rest in `slam_node`.

| option | real-car value | class | rationale |
|---|---|---|---|
| `scan_time_offset` | −0.02818 s | measured | the Hokuyo header stamps are 28.18 ms late (joint calibration; urg_node with `calibrate_time: false`, see below). **Set to 0 when the driver corrects its stamps** (`calibrate_time: true` or `default_user_latency`), or the scan is corrected twice |
| `floor_mask` | bearing −45…+90°, range < 5 m | measured | the lidar sees the floor ahead-left (map README) |
| `odom_speed_only` | true | measured | the steering-derived yaw rate of `/vesc/odom` is 1.6–2.7× the true one, and still 1.6–1.9× on fast laps with the identified steering map (tire slip); the gyro's is right. Only the forward wheel displacement is used, along the gyro heading |
| `odom_speed_scale` | 1.1269 / 1.0855 / 0.9849 (taped / normal / slick tires) | measured | identified ERPM per m/s 3059.3 / 3175.9 / 3500.5 (sysid) against `vesc.yaml` 3447.54; 1.0 once `vesc.yaml` has the identified gain. Remaining wheel/GT distance on the 14 grip laps 0.998–1.019 |
| slip gate `max_accel` | 6.5 / 9.0 / 7.0 m/s² (taped / normal / slick) | derived | p99.9 of the gate's own measure hypot(wheel dv/dt over 0.1 s, v·ω) in grip (GLIM-labelled) on one fast lap of the tire set; for tires that spin under the VESC setpoint ramp (taped, slick: μ·g below it) capped at the ramp in wheel speed (25,100 ERPM/s = 8.2 / 7.9 / 7.2 m/s²); rounded to 0.5. A wheel that speeds up or slows down faster, or a turn tighter at the wheel speed, than the car does in grip means the wheel motion is not the car's. Until 2026-11-15 μ·g of the sysid fit (3.76 / 13.19 / 5.78): too low for the wheel-based measure on taped and slick, and on normal tires above anything the car reaches (missed slip 8.8 % of the slip scans). 38 runs: lost 0.533 → 0.509 % (results/2026-11-15-tire-accel-limit) |
| slip gate `max_speed_error` | 0.5 m/s | **knob** | wheel velocity vs scan-matched velocity over 0.1 s; the scan-matched velocity's own error is p95 0.24 / p99 0.40 m/s (all runs, `scan_velocity_noise.csv`) |
| slip gate `hold_s` | 0.5 s | **knob** | stays closed this long after the last trigger |
| slip gate `window_s` | 0.1 s | fixed | 4 scans: the averaging window of both the scan-matched velocity and the wheel acceleration |
| `carry_velocity` | true | fixed | a tracking restart (relocalization correction) otherwise predicts the next scans at standstill; on the real data that is what turned a correct 0.1 m correction at speed into a 0.43 m along-track error for 4 s (launch_normal_2) |
| `reloc_min_score` | 0.45 | derived | the wrong-place p99, rounded up: over the sweep and kidnap searches on this map the wrong places scored (distinct alternatives > 0.5 m off, n = 1,160) reach p99 0.42 (max 0.50) and the correct best candidates p10 0.44 / median 0.51 (1,185 searches); 0.45 accepts 86 % of the correct ones, the sim value 0.6 7 % (REAL_CAR.md) |
| `reloc_hold_next_search_only` | true | fixed | a held far relocalization candidate (> 0.5 m / 10° from the estimate) is verified only by the next search; a search that is not accepted (low score, ambiguous) drops it. Without it a stale candidate waited for any later accepted search, so on map f's left straight a +3 m along-track look-alike was verified two laps later by the same shift (2.98 m wrong relocalization). 38 real runs and the kidnap test bit-identical; Isaac 52 replays: only that bag changes (results/2026-11-15-reloc-lookalike). slam_node 13785d56 or later |
| `reloc_along_odom_guard` | true | fixed | refuse a far relocalization result that differs from the estimate only along the track (lateral < 0.5 m, heading < 10°) by more than 3σ of the wheel's along-track bound (σ² = position floor² + (scale σ × distance)², the published covariance's along-track terms) since the map last observed the along-track direction at a scan scoring ≥ lost_score, with the slip gate open throughout, no tracking restart, and the estimate following the wheel; needs `slip_gate`. Isaac map f with the real-car config: blocks the +2.8–3.0 m left-straight look-alike that two consecutive searches verified (`reloc_hold_next_search_only` leaves that path open). 38 + 38 real runs bit-identical with the identified and with the uncalibrated `vesc.yaml` wheel speed; 0 of 174 right far Applies refused; Isaac 52 + 23 + 52 replays: only E_def_fix_4's poses change (results/2026-11-16-reloc-straight). Failure mode, not seen: a right along-track recovery refused until the next corner when the wheel carries a wrong estimate beyond 3σ with the gate open (odometry scale error > ~5 % before the map scale has data). Under the real car's wheel slip (results/2026-11-16-guard-slip: the real normal tires' slip-ratio model added to the Isaac wheel, 100 bags): 0 right recoveries or useful Confirms refused, 1 wrong Apply (3.0 m) blocked; at twice that slip wrong Applies 15 → 1, but 3 right recoveries delayed 0.25–1.5 s (error up to 0.77–1.22 m meanwhile) while the wheel held an estimate 0.5–0.6 m off; `reloc_along_slip_coef` removes these |
| `reloc_along_guard_near` | false | fixed | the test of `reloc_along_odom_guard` applied to a near result (within 0.5 m / 10° of the estimate, otherwise applied at once): refused when it differs only along the track by more than the same 3σ while the wheel pins the estimate; needs `slip_gate`. Synchronous replays of 48 Isaac live bags on map f: refuses the 5 Confirms that moved a 0.06-0.08 m estimate 0.30-0.46 m along a straight (max error 0.74 / 0.44 / 0.39 / 0.36 / 0.39 → 0.10 / 0.08 / 0.29 / 0.07 / 0.07 m); Isaac 52 + 23 + 52 and real 38 + 38 bit-identical (results/2026-11-16-false-lost). Off on the car: the real wheel's slip makes it refuse useful corrections (results/2026-11-16-guard-slip; Isaac with the real normal tires' slip model: 4 useful Confirms refused, 0.21–0.29 m errors they would have cut to 0.01–0.03 m, one bag lost 1.8 s later; twice that slip: lost > 0.3 m 2.56 → 4.13 % on the 32 live bags). The 5 look-alikes sat 0.30–0.46 m along the track after accelerations that leave the real normal-tire wheel 0.17–0.22 m (1σ) off, so the wheel cannot tell them from a slip correction; with `reloc_along_slip_coef` it is safe but refuses nothing. Not in slam_node 79504b34 (2026-11-16 04:39), which ignores the key |
| `reloc_along_slip_coef` | 0 (off); for the car 0.0107 / 0.0277 / 0.0095 s²/m (normal / taped / slick tires) from the next slam_node build | measured | the wheel's longitudinal slip in the along-track pin's 1σ of both guards: σ² = floor² + (scale σ·d)² + (c·J)², J = the range (max − min) of w²/2 since the pin (w = the wheel speed averaged over the slip gate's window; over one acceleration or braking phase J = ∫v·a dt), c = the tire set's slip ratio per m/s² (the larger of the drive / brake least-squares fits of dv = v·(c_d·a⁺ + c_b·a⁻), sysid wheel speed against GLIM at gate-open samples, 0.1 s windows, 38 real runs: normal 0.0088 / 0.0107, taped 0.0277 / 0.0168, slick 0.0031 / 0.0095). With the gate open the normal-tire wheel runs ahead of the car by p99 0.18 / 0.30 / 0.33 m after 2 / 5 / 10 m (max 0.40 m; launches and corner exits at 6–8 m/s²): beyond the bound without the term in 6–11 % of those windows, with it ≤ 1.4 %. A residual scale σ cannot cover it (the excess comes from speed changes, not distance). The integral ∫|v·a| dt instead of the range sums the wheel-speed noise (Isaac: ~10 m²/s² per s at constant speed) and lost 70 of the far guard's 99 wrong-result refusals. Isaac with twice the real slip: removes the far guard's 3 delayed right recoveries and keeps its wrong-Apply blocks; at the real slip and with the simulator's wheel the poses equal the far guard's; real 38 + 38 bit-identical with and without (the room's scans observe the along-track direction). On a new track re-derive c from one fast lap per tire set (as `max_accel`). Not in slam_node 79504b34 |
| `slip_gate_settled_check` | true | fixed | over a window that holds scans predicted with the gate closed, compare wheel and scan velocity only where the scans settle the front end within the hold: along-track information ratio r ≥ 0.35 at 40 Hz, 0.5 s (κ = r/(1+r) ≥ 1 − exp(−6·T_scan/hold_s)) at both window ends. Breaks the closed-gate lock on weakly observed straights. 38 real runs: lost 0.59 → 0.53 %, runs ending lost 1 → 0 (results/2026-11-15-slip-gate, -slip-gate-live). slam_node 81bc1c8c or later |

## Knobs

1. **Ambiguity margin** (0.05). Higher = fewer wrong relocalizations on a self-similar track, slower recovery.
   Why it is a knob and not derived: it is a decision threshold between two errors (accepting a
   wrong place vs refusing a right one), and where the trade-off sits depends on how
   self-similar a given track is: on the score gap between the true place and its best look-alike,
   which is a property of the track, not of a sensor. No measured sensor quantity sets it.
   It matters less since the two-step check (RESULTS §8.4): a wrong match must also be confirmed
   by an independent second search, which is what removed the one divergence the margin let
   through. 0.05 is the first value tried, not tuned; it has not been changed since.

2. **Slip-gate speed error** (0.5 m/s; real car only, table above).
3. **Slip-gate hold** (0.5 s; real car only).

   Items 2 and 3 say how much wheel/scan disagreement counts as slip and how long the wheel
   speed stays ignored after it: decision thresholds between trusting a slipping wheel and
   ignoring a good one. Ignoring a good wheel costs little (the front end falls back to gyro +
   scans, which holds almost everywhere on the real data), so both lean towards closing. First
   values tried, not tuned; on the real data 0.3-0.5 m/s and 0.25-1.0 s give the same results,
   1.0 m/s lets slip through (time lost 0.92 % instead of 0.69 %).

In the simulator the ambiguity margin is the only knob. Every other value is measured, derived or a Cartographer/stack constant.
The two design changes against Cartographer (odometry in the extrapolator, rotation prior at the
prediction) are not knobs: they were kept because they beat the stack configuration beyond the
CI (RESULTS §8).

## Scan stamps from urg_node (read from its source, 2026-12-03)

`urg_node` (ROS 2) stamps each scan as: PC receive time + `system_latency` + `user_latency` + an angular offset
(`(angle_min + π) / 2π × scan period`, +3.1 ms for a 270° UST at 40 Hz).

- `calibrate_time: false` (the old car): `system_latency` = 0, so the stamp is the receive time, after the sweep, the
  sensor's processing, the Ethernet transfer and the driver. This matches the 28.18 ms measured by the joint fit.
- `calibrate_time: true`: at start (and every reconnect) the driver pauses a few seconds, compares the lidar's clock and
  its scan stamps with the PC clock 10 times and uses the median as `system_latency` (negative: stamps move toward the
  measurement). Marked "still experimental" in the code; measured once, it does not follow clock drift.
- `default_user_latency` (s): a fixed correction added to every stamp, for a measured value.

**`calibrate_time: true` is broken on unicorn3** (2026-12-03): two starts gave `system_latency` −102048 s and +87327 s,
so scans were stamped a day off. unicorn3 uses `calibrate_time: false` with `default_user_latency: -0.02818`: the scan
reaches subscribers 28.1 ms after its stamp (p50; 27.8-28.4 ms, 3 × 2 s, `cars/unicorn3/sensors/hokuyo.launch.xml`).

Plan for a new car: correct in the driver (so SLAM, perception, recordings and ur-pit all get the right time) with a
fixed `default_user_latency` from a joint fit on one recorded run, and keep `scan_time_offset: 0`.

