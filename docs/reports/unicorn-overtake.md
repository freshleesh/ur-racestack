# unicorn-overtake

Summary: the lane change planner matches the original to 1e-13 m. The SQP planner does **not** have
per-solve parity with the original, and on this problem cannot: scipy's SLSQP disagrees with itself
by the same amount when `x0` changes by 1e-15. See section 3.

## 1. Ported

Originals are under `unicorn-racing-stack/`.

| Original | Lines | Rust module |
|---|---|---|
| `planner/sqp_planner/sqp_planner/sqp_avoidance_node.py` | 681 | `sqp.rs` (`SqpAvoidance`, `SqpProblem`) |
| `planner/lane_change_planner/lane_change_planner/change_avoidance_node.py` | 1044 | `lane_change.rs` (`LaneChange`) |
| scipy 1.18.1 `optimize/src/slsqp.c` | 1010 | `slsqp.rs`, `lsq.rs` |
| scipy 1.18.1 `optimize/src/nnls.c` | 253 | `nnls.rs` |
| scipy 1.18.1 `_slsqp_py.py`, `_numdiff.py`, `_slsqpmodule.c` (driver loop, forward differences, bound clamp) | parts | `slsqp.rs` |
| ForzaETH/CCMA `src/ccma/ccma.py` (Pascal kernel, padding mode) | 400 | `ccma.rs` |
| `trajectory_planning_helpers/calc_head_curv_num.py` (open paths) | parts | `head_curv.rs` |
| `race_utils/f110_utils/libs/grid_filter/grid_filter/grid_filter.py` | 75 | `grid_filter.rs` |
| NumPy `linspace`, `interp`, `sum` (pairwise rounding) | n/a | `npy.rs` |

**Solver.** The optimizer is `scipy.optimize.minimize(method='SLSQP', jac='10-point', options={'ftol':
0.1, 'maxiter': 20})`. `'10-point'` is not a known method, so scipy silently uses forward differences
with an absolute step of 1.49e-8.

The stack pins `scipy==1.17.1` in `requirements.txt`. The baseline interpreter loads 1.18.1 from
`~/.local`, which precedes `baseline/.env` on `sys.path`. I ported the 1.18.1 source and ran the
original under both: all 467 solves give bit-identical `x` and the same status, so these results
apply to the pinned version too.

I ported scipy's C implementation directly to safe Rust, including its forward differences and
bound clamping. A general QP or NLP crate would change what is being compared. I did not evaluate
the `slsqp` crate on crates.io: to compare against scipy 1.18.1 the code had to follow that
version's source.

Differences from the C code:
- LAPACK and BLAS calls are hand-written, so rounding differs from OpenBLAS.
- The underflow-rescaling branches of `dlarfg`, `dlarfgp` and `dlartgp` are left out.
- `dgelsy` is replaced by a pivoted QR. It is only reached with no inequalities and no bounds, so
  the planners never use it. Two small test problems exercise it.

Helpers that would suit `unicorn-core` later: `npy.rs`, `ccma.rs`, `head_curv.rs`, `grid_filter.rs`.

## 2. Not ported

- **Debug markers:** `visualize_sqp`, `visualize_dynamic_spliner`, `visualize_spline_samples`,
  `publish_start_end_markers`, `publish_lane_markers`, `lane_viz_loop`. Also the
  `/planner/avoidance/lane_offset` republish, which only feeds that visualization.
- **matplotlib** lane plot and the `vis` parameter.
- **`update_waypoints.py`**: another agent has it, as instructed.
- **`measure` latency publisher and parameter log text:** left for the node layer.
- **Values computed and never read** are dropped: `global_traj_kappas`, `danger_flag`, `max_kappa`,
  `cur_v`, `local_wpnts` contents, the lane planner's `initial_guess`, apex and `s_avoidance`
  contents. `min_radius` is kept because computing it can raise in the original.

Unfinished: there is no closed-loop test with either planner, and `unicorn-prediction` is not
connected. Predictions are plain inputs, and the planner reads only `PredictionArray.id` and whether
`predictions` is empty.

## 3. Verification

`baseline/gen_unicorn_overtake_fixtures.py` runs the real constructors, callbacks and `loop()` of
both nodes with `rclpy` and message modules stubbed, on `stack_master/maps/f`. It writes
`baseline/fixtures/overtake_golden.json`. Scenarios: positions around the lap, opponents on either
side, moving and static, finish-line wrap and straddle, `ot_sectors.yaml` sector boundaries,
infeasible cases, missing messages, and warm-started 20 Hz sequences.

```
baseline/.env/bin/python baseline/gen_unicorn_overtake_fixtures.py
CARGO_TARGET_DIR=target/unicorn-overtake cargo test --release -p unicorn-overtake -- --nocapture --test-threads=1
```

All 24 tests pass: 7 unit, 5 components, 2 lane, 6 robustness, 4 SQP. The SQP assertions on solver
output are regression limits set from measured values. They are **not** a parity claim.

### Components

| Item | Inputs | Worst difference |
|---|---|---|
| CCMA, widths (10,3), (10,5) | 11 paths | 1.1e-14 m |
| Lanes (s, d, x, y, psi, kappa) | 2 lanes on map f | 1.4e-14 |
| `calc_head_curv_num` | 4 paths | below 1e-10 (test limit) |
| Erosion, 7x7 | f.png, cell counts and 4000 probes | exact |
| NNLS against `scipy.optimize.nnls` | 200 random, a fifth with a repeated column | x 1.3e-9, rnorm 2e-15 |
| SLSQP on 8 small problems | see `tests/components.rs` | same status; x below 1e-5, except below |

The exception among the small problems is `incompatible_ineq`, which has no solution. Status matches
(8), but iterations are 11 against 17 and x differs by 7e-4.

### Lane change planner: parity holds

310 ticks in 241 cases, 257 published paths. Worst difference in s, d, x, y, v and the merger:
**7.1e-14**. Publication decisions, clears and committed side match on every tick. The tolerance
asserted is 1e-6. Psi and kappa are not compared at node level for this planner, only on the lanes
and in the curvature test.

### SQP planner: everything except the solver result matches

- **Solver inputs:** bounds, obstacle indices, centres, distances, side, delta_s and desired_dd match
  on all 467 solves, worst 9.7e-16. This includes the wrap cases.
- **Objective:** bit-exact on all 467 recorded solutions.
- **Exceptions:** 14 ticks raise in Python, and all 14 return `Err` in Rust.
- **Post-processing:** where the solutions agree within 1e-6 (36 ticks), the path, s, d, psi, v and
  0.1 x kappa agree within 4.7e-7.
- **`jac='10-point'`:** gives results identical to `jac=None` on all 467 solves.

### SQP solver: no parity on individual solves

Tolerance used for "matching": |dx|inf below 1e-6 m. Same recorded inputs on both sides, 468 solves.

| | scipy | Rust |
|---|---|---|
| Raised (bounds cross) | 1 | 1 |
| Non-success | 319 (68%) | 316 (68%) |
| Success on one side only | 5 solves | |
| Same status / same iteration count | 370 / 322 of 467 | |

Split by whether the linearized constraints were ever inconsistent, so that SLSQP had to solve its
augmented subproblem. The split is taken from the Rust run.

| Group | Solves | Status differs | \|x_py - x_rs\|inf p50 / p90 / p99 / max (m) | \|f_py - f_rs\| p50 / max, both success |
|---|---|---|---|---|
| Never augmented | 50 | 0 | 4.7e-12 / 1.9e-8 / 1.8e-7 / 5.0e-7 | 4.1e-10 / 8.9e-6 |
| Augmented at least once | 417 | 97 | 4.6e-7 / 0.20 / 1.83 / 2.14 | 1.1e-3 / 34.8 |

120 of 467 solves differ by more than 1e-3 m.

Reference: scipy against scipy, the same solves with `x0` multiplied by `1 + rel * U(-1, 1)`.

| rel | scipy vs scipy p50 / p90 / max (m) | flips | port vs port p90 / max (m) | flips |
|---|---|---|---|---|
| 1e-15 | 1.6e-3 / 0.24 / 2.04 | 6 | 0.23 / 2.21 | 4 |
| 1e-14 | 2.4e-4 / 0.21 / 2.32 | 6 | 0.21 / 2.21 | 4 |
| 1e-13 | 1.1e-4 / 0.25 / 2.43 | 9 | 0.21 / 2.13 | 6 |

So a rounding-sized change to the start moves scipy's own answer as far as the port differs from it.
Per-iteration traces on 5 divergent cases show the mechanism in the 4 that started out close: the
sides agree to 1e-6 or better for one or two iterations, then jump by 0.02 to 2.2 m within one
iteration. The fifth, `sweep_moving_66`, already differs by 1.27 m after iteration 1. I did not isolate which decision
forks. The likely source is the near-degenerate augmented subproblem, where the feasibility test can
decide on rounding. That explanation is unverified. Section 8 shows that most augmented solves have no
feasible point at all, and that `consecutive_points_constraint` is not what triggers them. I also cannot exclude a bug confined to the
augmented path, but half of those 417 solves agree within 4.6e-7, which a systematic bug would not
allow.

Quality, where both succeed (147 solves): the objective is lower in Rust in 85 and in scipy in 62,
with means 52.5 and 52.8, so neither is better. Worst constraint violation has the same distribution
on both sides: p50 7e-10, p90 0.03, max 0.09 m. With `ftol=0.1`, a reported success can miss the
constraints by 9 cm, on both sides.

Node level, 467 solves with warm start: both publish a path in 146, both empty in 313, scipy only in
2, Rust only in 6. Maximum distance between paths when both publish: **p50 1.9 cm, p90 13 cm, p99
32 cm, max 55 cm**. The warm start had diverged by more than 1e-9 on 70 ticks.

**What this means:** the port is the same algorithm with the same inputs, and has the same failure
rate within measurement. It will not reproduce individual paths from a Python run, and neither would
a second Python run with slightly different input.

### Unverified

- The failure rates are **for these inputs**, which deliberately include close and infeasible
  situations: section 8 proves 325 of the 467 solves have no feasible point. They do not predict a race. No closed-loop run was done on either side.
- Compared against scipy 1.18.1 (fixtures) and 1.17.1 (bit-identical solutions from the original,
  Rust not re-run separately because the fixture would be the same). Older Fortran versions are not
  tested. `.install_utils/build_packages_on_car.sh` also lists the apt `python3-scipy`, and I did not
  check which one wins on the car.
- CCMA is ForzaETH master as fetched on 2026-11-07. The stack installs it unpinned, and I could not
  read the commit id (GitHub API rate limit). `baseline/third_party/ccma/` holds the copy used.
- `/global_waypoints_scaled` and `/global_waypoints_updated` are the raw IQP waypoints here, not the
  output of the velocity scaler or updater. The occupancy grid is built from f.png by my reading of
  map_server's trinary rule, in both languages.
- The extreme-value rescaling branches left out of the Householder helpers are untested.
- Tests enable `serde_json/float_roundtrip`. Without it, `GlobalWaypoints::load` in `unicorn-core` may
  read values 1 ULP off the file. This is not measured for production builds, and is worth moving to
  the root manifest.

## 4. Measured improvements

Time per `loop()` / `step()` on identical recorded inputs, excluding callbacks. Python has markers
disabled to match what Rust does. Machine: load average 37 to 44 from parallel jobs during the
measurement, so core 3 was shared and the Python figures in particular are noisy. Each entry is 5
repeats. Data is in `results/unicorn_overtake_*timing*.json`.

```
taskset -c 3 target/unicorn-overtake/release/examples/overtake_bench 5 out.json
taskset -c 3 baseline/.env/bin/python baseline/gen_unicorn_overtake_fixtures.py --timing --repeats 5 --out out.json
```

| Planner, ticks | | Mean per repeat (µs) | p50 (µs) | p95 (µs) |
|---|---|---|---|---|
| SQP, 475 | Rust run 1 | 382, 386, 610, 630, 599 | 316 to 537 | 767 to 1224 |
| | Rust run 2 | 370, 370, 388, 375, 369 | 307 to 316 | 736 to 749 |
| | Python | 18609, 18701, 29900, 32504, 33904 | 19916 to 31252 | 27700 to 67780 |
| Lane change, 259 | Rust run 1 | 490, 356, 325, 318, 317 | 271 to 382 | 545 to 908 |
| | Rust run 2 | 303, 303, 303, 303, 305 | 259 to 260 | 516 to 523 |
| | Python | 14109, 11800, 12228, 11473, 8301 | 6381 to 11693 | 16479 to 32308 |

Comparing the quietest repeats of each: **SQP about 50x** (369 µs vs 18609 µs), **lane change about
27x** (303 µs vs 8301 µs). Rust's worst per-call time in run 2 was 1.1 ms for SQP and 0.6 ms for lane
change; Python's were 138 ms and 53 ms under this load.

Caveats:
- The two sides do not take the same solver path on every tick, so the SQP ratio is across the set,
  not per solve. Mean iteration counts were not compared directly.
- Part of the SQP gain is that Rust computes `e_psi` once per solve, while the original rescans the
  waypoints on every evaluation of `psi_constraint`.
- Python with markers on (3 repeats) overlapped the markers-off figures, so this load cannot resolve
  the marker cost: `results/unicorn_overtake_python_timing_markers.json`.

Not an improvement: path quality and failure rate. Those are the same within noise. Memory was not
measured.

## 5. Bugs found in the original

Line numbers are for the two node files. All are preserved in results. "Err" means the Rust port
returns an error where Python raises; the node layer decides what to do, rather than the node dying.

**`sqp_avoidance_node.py`**

| Line | Problem | Concrete input | Treatment |
|---|---|---|---|
| 404, 412-413, 420 | Obstacle indices compare wrapped obstacle s with unwrapped `s_avoidance`. If `s_end` maps more than one index before `s_start`, `np.full` gets a negative count and raises `ValueError`, killing the timer. | An opponent ahead of the finish line while the car is before it: `sequence_3`, `sequence_4` raise on 7 ticks; also `sweep_static_13`, `sweep_moving_126/154/192`. **This is reachable in normal driving.** | Err |
| 404 | Same comparison when no exception occurs: an obstacle past the line maps to the first indices, at the car, not ahead of it. | `wrap_moving_*` cases; only 4 of 24 succeed | Preserved |
| 203, 207, 209 | After the first prediction, `self.obs` and `self.obs_predict` are one object, so each tracking message prepends to it and the list grows until the next prediction. | With `avoid_static_obs`: one prediction, then 4 tracking messages give lengths 1, 2, 3, 4, 5 | Preserved |
| 527 | `abs(desired_dd)` loses the sign, so a car heading right is required to move left at the first step. | 74 recorded solves have negative `desired_dd` | Preserved |
| 535 | `consecutive_points_constraint` returns only +1 or -1, so its gradient is zero. Any -1 is an unsatisfiable linear row. | Tested in section 8: not a main cause. A differentiable form barely changes augmented solves (417 to 416) or success. | Preserved, flag available |
| 580 | `jac='10-point'` is not a method and is silently ignored. | Identical to `jac=None` on 467 solves | Preserved |
| 417 | `% self.max_opp_idx` takes metres modulo an index count (777 on map f), so unwrapped s is not wrapped and a lookup past the line finds the end of the lap. | s = 78 on a 77.65 m lap | Preserved |
| 256, 431 | `wait_for_messages` does not wait for `/global_waypoints_updated`, and `%None` raises. The result only feeds `min_radius`, which nothing reads. | `missing_updated_waypoints` | Err |
| 417 | No wait for `/opponent_trajectory` either, for an obstacle spanning more than one index. | `missing_opponent_trajectory` | Err |
| 525 | `cur_yaw` is unset until the first frenet odometry, and `wait_for_messages` does not wait for it. By reading only; not run. | | Err |
| 580 | `lb > ub` on a narrow track raises in `minimize`. | `narrow=0.2` with `spline_bound_mindist=0.3` | Err |
| 486 | `id=len(evasion_wpnts)` is evaluated on the empty list, so every waypoint id is 0. | All paths | Preserved |
| 488 | Warm start survives when overtaking stops, and may come from a different obstacle. By reading. | | Preserved |
| `loop` | With no obstacle or outside an OT section nothing is published on `otwpnts`, so the last path stays current for subscribers. By reading. | | Preserved |

Map f: `ot_sectors.yaml` has `ot_flag: false` for both sectors, and
`state_machine_node.py:487-488` builds `overtake_zones` only from flagged sectors. So unless the flag
is changed live (line 519), `/ot_section_check` is always false and the SQP planner never solves on
this map as configured. Tests force it true, and one case per sector uses the yaml flag. The lane
change planner, the launch default, does not read that topic.

**`change_avoidance_node.py`**

| Line | Problem | Concrete input | Treatment |
|---|---|---|---|
| 422, 591, 1001 | Only perception obstacles are deep-copied. Prediction obstacles are edited in place, so `s_end` elongation accumulates each tick until the next prediction message. | At 20.0 m, with one prediction and 5 ticks: `s_end` 22.45, 22.73, 23.12, 23.66, 24.42 | Preserved |
| 642 | Gap averages divide a sum over all obstacles by the count of one side. | | Preserved |
| 449-450, 622 | Every obstacle's gap uses the same waypoint, `gb_idxs[0]`. | | Preserved |
| 769 | Every waypoint id is 0. | All paths | Preserved |
| 50 | `lookahead` is a fixed 15, not a parameter. | | Preserved, field on params |
| GridFilter | With no `/map`, every point is outside, so the planner silently never overtakes. Nothing waits for it. | `no_map_is_outside` | Preserved |

**scipy 1.18.1 `slsqp.c`** (kept for parity)
- `badlin` is a local reset on every re-entry from Python, so an inconsistent linearization can still
  pass the post-line-search convergence check.
- `nnls.c` writes `indices[-1]` if the passive set empties in the inner loop. The Rust port stops that
  loop instead; this does not change valid results and is not observed in the tests.

Other fixes for robustness, which do not change results for valid input: zero waypoint spacing
returns an error where Python raises `OverflowError` (counts above 1e7 are also rejected), and
`avoidance_resolution` below 4 returns an error.

## 6. Follow-ups for the ROS 2 node layer

Both nodes: QoS is `QoSProfile(depth=10)` (reliable, volatile) on every topic listed here. Convert
`Float32MultiArray` to f32 at the boundary. Rust returns f64. Decide what to do with `Err`: the
original node dies; the suggested behaviour is to log it, publish nothing and keep running.

**`SqpAvoidance`** (node `sqp_avoidance_node`, launched as `planner_sqp`), timer 20 Hz → `step(now)`

| Direction | Topic | Type | Method |
|---|---|---|---|
| sub | `/tracking/obstacles` | ObstacleArray | `obs_perception_cb` |
| sub | `/opponent_prediction/obstacles` | ObstacleArray | `obs_prediction_cb` |
| sub | `/car_state/odom_frenet` | Odometry | `state_frenet_cb`: `x`=s, `y`=d, `yaw`=`quat2euler` yaw, `vx`=twist x |
| sub | `/car_state/odom` | Odometry | `state_cartesian_cb` |
| sub | `/global_waypoints_scaled` | WpntArray | `scaled_wpnts_cb` |
| sub | `/global_waypoints_updated` | WpntArray | `updated_wpnts_cb` |
| sub | `/global_waypoints` | WpntArray | constructor argument; wait for it |
| sub | `/behavior_strategy` | BehaviorStrategy | `behavior_cb` |
| sub | `/opponent_trajectory` | OpponentTrajectory | `opponent_trajectory_cb` |
| sub | `/ot_section_check` | Bool | `ot_sections_check_cb` |
| pub | `/planner/avoidance/otwpnts` | OTWpntArray | `SqpOutput.evasion`, frame `map` |
| pub | `/planner/avoidance/merger` | Float32MultiArray | `SqpOutput.merger` |
| pub | `/planner/avoidance/markers_sqp` | MarkerArray | DELETEALL when `clear_markers`; cylinders optional |
| pub | `/planner/pspliner_sqp/latency` | Float32 | if `measure` |

Parameters (`SqpParams`): `evasion_dist` 0.3 [0, 1.25], `obs_traj_tresh` 1.0 [0.1, 2], `spline_bound_mindist`
0.3 [0.05, 1], `lookahead_dist` 10 [1, 50], `avoidance_resolution` 10 [10, 100],
`back_to_raceline_before` 6 [0.5, 10], `back_to_raceline_after` 8 [0.5, 10], `avoid_static_obs` false;
also `measure` false. No yaml overrides were found in `stack_master/config`. Changing
`avoidance_resolution` while a warm start exists gives `Err` on every tick, where the original raises
`IndexError` and dies, so call `reset_warm_start` when changing it.

**`LaneChange`** (node `change_avoidance_node`, launched as `planner_change`, the default `ot_planner`),
timer 20 Hz → `step(now)`; the 5 Hz marker timer is not ported.

| Direction | Topic | Type | Method |
|---|---|---|---|
| sub | `/tracking/obstacles` | ObstacleArray | `obs_perception_cb` |
| sub | `/opponent_prediction/obstacles` | ObstacleArray | `obs_prediction_cb` |
| sub | `/opponent_prediction/obstacles_pred` | PredictionArray | `obstacle_prediction_cb(msg, now)` |
| sub | `/opponent_prediction/force_trailing` | Bool | `force_trailing_cb`; defaults to trailing |
| sub | `/car_state/odom_frenet` | Odometry | `state_frenet_cb(s, d)` |
| sub | `/car_state/odom` | Odometry | `state_cartesian_cb` |
| sub | `/behavior_strategy` | BehaviorStrategy | `behavior_cb` |
| sub | `/global_waypoints` | WpntArray | constructor argument; wait for it |
| sub | `/global_waypoints_scaled` | WpntArray | `scaled_wpnts_cb` |
| sub | `/global_waypoints_updated` | WpntArray | not read by planning, only stored in the original |
| sub | `/centerline_waypoints` | WpntArray | `center_wpnts_cb` |
| sub | `/map` | OccupancyGrid, depth 1, **transient local** | `map_cb`; first map wins, erosion kernel 7 |
| pub | `/planner/avoidance/otwpnts` | OTWpntArray | `LaneChangeOutput.evasion` |
| pub | `/planner/avoidance/merger` | Float32MultiArray | `LaneChangeOutput.merger` |
| pub | `/planner/avoidance/markers_sqp`, `/spline_sample_points`, `/planner/avoidance/start_end_markers` | MarkerArray | DELETEALL when `cleared`; contents optional |
| pub | `/planner/avoidance/lane_markers`, `/planner/avoidance/lane_offset` | MarkerArray, Float32MultiArray | optional visualization |
| pub | `/planner/pspliner_sqp/latency` | Float32 | if `measure` |

Parameters (`LaneChangeParams`): `evasion_dist` 0.3 [0, 1.25], `safety_margin` 0.1 [0, 1],
`back_to_raceline_before` 3 [0, 30], `back_to_raceline_after` 3 [0, 30], `obs_traj_tresh` 2 [0.1, 2],
`spline_bound_mindist` 0.3 [0.05, 1], `lane_offset` 0.35 [0, 1.5], `pred_timeout` 0.5 [0.05, 5],
`max_evasion_start_offset` 0.8 [0.1, 2]; also `measure` and `vis`, both false. Use `set_lane_offset`
for live changes, since it regenerates the lanes; other fields can be set directly.

Prediction input: pass the `unicorn_core::msgs::PredictionArray` from `unicorn-prediction`. Only `id`
and emptiness are read.

## 7. ROS 2 nodes

Run `cargo fmt` and `cargo clippy --all-targets` on this crate: both are clean, and all crate tests
still pass. Clippy's `needless_range_loop` is allowed in `lsq.rs`, `nnls.rs` and `slsqp.rs`, to stay
comparable with the C source. `neg_cmp_op_on_partial_ord` is allowed in `lsq.rs`, where `!(a >= b)`
must send NaN to the failure branch. `approx_constant` is allowed on the friction value 0.318. The
three warnings in `unicorn-core/src/spline.rs` are outside this crate and were left.

| Executable | Source | Launch name |
|---|---|---|
| `change_avoidance_node` | `ros/src/bin/change_avoidance_node.rs` | `planner_change` (default `ot_planner`) |
| `sqp_avoidance_node` | `ros/src/bin/sqp_avoidance_node.rs` | `planner_sqp` |

Added to `ros/src/lib.rs`: `overtake_node::{Deferred, Log}`. Reused `planner_node` helpers.

**QoS.** Everything is reliable, volatile, keep-last 10, as `QoSProfile(depth=10)` in the originals,
except `/map`, which is reliable, transient-local, depth 1, copied from `GridFilter`. I copied the
originals' subscriber settings. I did not check every publisher's QoS. Publishers I read:
`/behavior_strategy` and `/ot_section_check` (depth 1), `/global_waypoints_updated` and
`/global_waypoints_scaled` (depth 10), all reliable and volatile by default.

**Topics.** Section 6 lists them; all are kept, with these notes:

| Topic | Node | Note |
|---|---|---|
| `/planner/avoidance/markers_sqp` | both | One line instead of per-point cylinders; DELETEALL as before |
| `/spline_sample_points` | lane | One line instead of per-point spheres, and only on success. The original also draws them when the path is rejected at the start-offset check |
| `/planner/avoidance/start_end_markers` | lane | 4 spheres, as in the original. The original clears them with the others |
| `/planner/avoidance/lane_markers`, `lane_offset` | lane | 5 Hz. `lane_offset` publishes even with `markers:=false`, as it is not a marker |
| `/global_waypoints_updated` | lane | Subscribed and ignored, because the original stores it and never reads it |

No marker topic is read as data by another node: a search of the stack found only the planners
themselves publishing these.

**Parameters.** Same names, defaults and ranges as section 6, plus `markers` (default true) and `vis`
(accepted; logs a warning if true, since the plot is not ported). Out-of-range or wrong-type overrides
exit at startup with a clear error (confirmed, exit 1). Live changes work through the parameter
services.

**Differences from the originals, all from the "must not die" rule or r2r:**
- r2r cannot refuse a set. An out-of-range live value is logged and ignored by the planner, but `ros2
  param set` reports success and `ros2 param get` shows it. rclpy would refuse it.
- The descriptors' 0.001 step and range metadata are not enforced or exposed.
- Library `Err` is logged at most once per second per node, and the node keeps running, where the
  original's timer dies. This includes the finish-line `ValueError`, whose tick now publishes nothing.
- A live `avoidance_resolution` change resets the warm start, where the original raises `IndexError`.
- `measure` and `markers` are read at startup only. `measure` is the same in the original; `markers`
  is new.
- Time is system time, as in the other planner nodes, because the stack runs `use_sim_time` false.
- Messages from before the first `/global_waypoints` are kept, latest per topic, and replayed. The
  original handles them directly in its callbacks while blocked in the constructor.

**Smoke test** (docker, `ROS_DOMAIN_ID=14`, renamed with `-r __node:=planner_change` and `planner_sqp`,
real map `f` waypoints and `f.png`, inputs from an rclpy script):

| Check | Lane change (18/18) | SQP (7/7) |
|---|---|---|
| Nothing before `/global_waypoints`, then replay | yes | yes |
| Path, about 20 Hz, frame `map`, merger | 60 in 3 s | 30 in 1.5 s |
| Same path as the Python fixture, through ROS | **5.6e-15 m**, on case `sweep_0` | 9.2e-5 m on `sweep_moving_134`, a case the first solve converged on. Not expected to be exact, see section 3 |
| Idle behaviour | One empty path after 5 ticks, DELETEALL | DELETEALL each tick, no path |
| Gates | `force_trailing`, stale prediction (after `pred_timeout`) | `ot_section_check` false |
| Markers and `measure` latency | yes | Markers yes; `measure` not exercised |
| Live parameters | `lane_offset` regenerates lanes; bad `evasion_dist` ignored | `avoidance_resolution` 12 applied; 500 ignored |
| Bad input, then still planning | NaN and infinite obstacles, empty waypoints | Finish-line straddle (logged once per second), NaN obstacles, empty waypoints |

**Not exercised:** either node against the real ported peers (state machine, prediction, updater), in
a launch file, or in closed loop. `--params-file` was not tried; only `-p`. `/map` arriving before the
node starts (latched delivery) was exercised only as far as the publisher staying up from before
`/global_waypoints`. `sqp_avoidance_node` with `measure:=true`, and `markers:=false` on both, were not
run. RViz rendering was not looked at.

## 8. Fixes

All flags default to `false`. With them off the parity tests and fixture are untouched and pass. Tests
are in `crates/unicorn-overtake/tests/fixes.rs`, 7 tests, each failing input off then on. Numbers:

```
baseline/.env/bin/python baseline/gen_overtake_feasibility.py   # writes fixtures/overtake_feasible.json
cargo run --release -p unicorn-overtake --example overtake_fix_eval
```

| Flag | Defect (original) | What changed | Test | Measured, off → on | Known risk |
|---|---|---|---|---|---|
| `fix_sqp_wrap` | `sqp_avoidance_node.py:404, 412-413, 417, 420` | Obstacles are converted to the car's forward, unwrapped s frame before planning; opponent lookup uses `% max_s` | `sequence_3`, `sequence_4` raise off, none on; obstacle past the line moves off the car's index | Errors 14 → 3 of 501 ticks. Finish-line cases: errors 7 → 0, success 34/104 → 43/111, paths inside an obstacle 7 → 0 | Planning now runs on ticks that used to stop, including tight ones. Never closed-loop tested |
| `fix_sqp_obs_alias` | `:203-209` | Prediction and perception lists stay separate | List lengths 1,2,3,4,5,2 off; 1,2,2,2,2,2 on | No change on the recorded ticks (152/467 both): only one case reaches it | Low. Static and prediction entries of the same obstacle both remain |
| `fix_sqp_desired_dd` | `:527` | Keeps the sign of `desired_dd` | True heading violates the row off, satisfied on | **Worse:** 152 → 141 of 467. Feasible problems 142 → 133. Violation p90 0.060 → 0.084 | It exposes a conflict: when the car heads away from the chosen side, the correct first step can oppose `side_consistency_constraint` (`d >= 0`). Correct sign, not a better planner by itself. I would not enable it without closed-loop evidence |
| `fix_sqp_consecutive_constraint` | `:535` | `(a - ca)(b - cb) >= 0`, same feasible set, has a gradient | Slope and sign checks on the failing shape | **No gain:** solver alone 151 → 150 of 467; on feasible problems 132 → 131 of 142. Augmented 417 → 416 | Within the noise of section 3. Harmless and pointless on these inputs |
| `fix_lane_prediction_mutation` | `change_avoidance_node.py:422, 591, 1001` | Plans on copies of prediction obstacles | At s = 20, merger end grows off, constant on | Paths 257 → 257; 1 of 310 ticks differs, as few recorded ticks repeat a prediction | The elongation that accumulated could have been hiding a too-short return. Live, the accumulation happens on every tick between prediction messages when passing on the outside, so expect shorter avoidance windows there |
| `fix_lane_gap_average` | `:449-450, 622, 642` | Each obstacle votes using the waypoint beside it; averages use only that side's voters | Votes 2 left, 1 right: no side off (0.9 < 1.2), left on (0.7 > 0.6) | Paths 257 → 253, paths inside an obstacle 8 → 5, 8 of 310 ticks differ | Changes which side is chosen and drops 4 paths. Clearly a defect in arithmetic; whether the race improves is unmeasured |

Each flag is a field of `unicorn_overtake::sqp::SqpParams` or `unicorn_overtake::lane_change::LaneChangeParams`,
and a ROS parameter of the same name, read at startup (for example `-p fix_sqp_wrap:=true`). A live change
is logged and ignored, and a wrong type exits at startup.

### SQP: before and after

Node over all 501 recorded ticks, warm start as in a run. "Hit" is a published path with a point inside
an obstacle's box grown by 0.15 m (half the car). "Off" is a path leaving the track bounds. Violation is
under that setting's own constraints, on successful solves. Clearance is `|d - c| - min_dist` at obstacle
points, p10 of successful solves; negative means the solve reported success inside the required distance.

| Setting | Errors | Solves | Success | Rate | Paths: hit / off | Violation p50 / p90 | Mean objective | \|kappa\| p95 of paths | Clearance p10 |
|---|---|---|---|---|---|---|---|---|---|
| All off | 14 | 467 | 152 | 32.5% | 152: 7 / 0 | 0.000 / 0.060 | 51.9 | 1.140 | -0.064 |
| `fix_sqp_wrap` | 3 | 478 | 167 | 34.9% | 167: 0 / 0 | 0.000 / 0.054 | 57.8 | 1.164 | -0.060 |
| `fix_sqp_obs_alias` | 14 | 467 | 152 | 32.5% | 152: 7 / 0 | 0.000 / 0.060 | 51.9 | 1.140 | -0.064 |
| `fix_sqp_desired_dd` | 14 | 467 | 141 | 30.2% | 141: 7 / 0 | 0.000 / 0.084 | 48.7 | 1.070 | -0.085 |
| `fix_sqp_consecutive_constraint` | 14 | 467 | 150 | 32.1% | 150: 7 / 0 | 0.000 / 0.062 | 51.5 | 1.126 | -0.064 |
| All together | 3 | 478 | 154 | 32.2% | 154: 0 / 0 | 0.000 / 0.071 | 55.4 | 1.216 | -0.083 |

Means are over different sets of solves, so a mean objective is not a like-for-like comparison. Section 3
puts rounding noise at about 1 to 2% of solves, so only `fix_sqp_wrap` and `fix_sqp_desired_dd` differ
clearly from "all off" on the success rate. "All together" is worse than `fix_sqp_wrap` alone, because of
`fix_sqp_desired_dd`.

### Why 68% of solves fail: mostly no solution exists

The guess that the +1/-1 constraint was the main cause was wrong. `baseline/gen_overtake_feasibility.py`
solves a feasibility LP for each recorded problem. Its constraints are a relaxation of the original, so
"infeasible" is a proof.

| Recorded solves, 467 | Solver success | Solver failure |
|---|---|---|
| Has a feasible point: 142 | 130 (scipy) | 12 |
| Proven infeasible: 325 | 18 | 307 |

- On problems with a solution, the solver succeeds about **92%** of the time (scipy 130/142, Rust 132/142).
  Failure here is rare, and these 10 to 12 solves are what any solver fix can win.
- The 18 "successes" on infeasible problems are solves reported as converged because `ftol=0.1` tolerates
  the violation. They are not valid solutions.
- More iterations do not help: at `maxiter` 20, 50 and 200 successes are 151, 152 and 152, while status 9
  turns into status 8.
- So the 68% describes **my test inputs**, which were chosen to be close and hard. It does not predict a
  failure rate in a race. I did not break down which constraints make each problem infeasible; the one case
  I worked by hand (`sector0_forced_true`) needs more lateral change than the turning-radius limit allows
  at the solver's roughly 1 m spacing. A realistic rate needs recorded driving data, which I do not have.

### Decided not to fix

- **`jac='10-point'`** (`:580`): it is a no-op; removing it changes nothing.
- **`wait_for_messages` gaps** (`:256, 431`): the Rust node already logs and keeps running.
- **Every waypoint id being 0** (`:486`, `change_avoidance_node.py:769`), **stale warm start** (`:488`),
  **no empty path when idle in SQP**, **fixed `lookahead`**, **no wait for `/map`**: outside this request.
- **Replacing the formulation** to raise the 92%, or relaxing `side_consistency_constraint` to make
  `fix_sqp_desired_dd` usable: these are design changes, for you to decide.

### What this cannot be sure of

No flag has been tested in closed loop, so none is shown to make racing better. The path "hit" check uses
the obstacle boxes given on each tick, and is not a collision simulation. Smoke test with all four SQP flags
on: 7/7, and the finish-line straddle that logged errors now publishes 31 ticks with no error. The lane flags
were only started with `-p`; their effect through ROS was not exercised.
