# unicorn-state-machine

Port of `unicorn-racing-stack/state_machine/`, the racing state machine. State sequence, transition
return site and local waypoints matched the original on all 21,245 compared ticks. The tests drive
the Python node with rclpy and messages stubbed, on scripted planner paths. The ROS 2 node is smoke
tested in docker (section 7), but nothing has run against the real peer nodes or in closed loop.

## 1. Ported

| Original (`state_machine/state_machine/`) | Lines | Rust (`crates/unicorn-state-machine/src/`) |
|---|---:|---|
| `states_types.py` | 12 | `types.rs`: `StateType`, plus `WpntSource`, `TransitionSite`, `Override` |
| `state_transitions.py` | 170 | `transitions.rs`: one function per transition, exhaustive `match` on `StateType` |
| `states.py` | 44 | `states.rs`: exhaustive `match` on `WpntSource`, plus the slicing helpers |
| `state_machine_params.py` | 310 | `params.rs`: names, defaults and declared ranges; live updates through `StateMachine::set_param` |
| `state_machine_node.py` | 1736 | `machine.rs` (node), `waypoint_data.rs`, `sectors.rs`, `debug.rs` (typed `/state_machine/debug` snapshot) |
| `vel_planner.calc_vel_profile` (external) | n/a | `velocity.rs`: `trait VelocityPlanner`, implemented by `GlobalplanVelocity` over `unicorn_globalplan::vel_planner` |
| `tph.calc_ax_profile` (external) | n/a | Inline in `update_velocity`: `(v1² - v0²) / (2 el)` |

Other imports: `transforms3d.quat2euler` is not needed, because `msgs::Odom` already carries yaw and
nothing reads yaw (see 5.1). `tph.import_veh_dyn_info` is `unicorn_globalplan::config`.

Design:
- `StateType` keeps all 8 original states. `WpntSource` has only the 5 values that `self.states` can
  look up, so the original's possible `KeyError` for TRAILING, ATTACK or LOSTLINE cannot be expressed.
- `step(now)` is the timer body and returns `&StepOutput`, including the transition's return value
  and site.
- Message and clock inputs are explicit, so runs are reproducible.
- To move into `unicorn-core` later: `machine::WpntArray` (`msgs.rs` has only `OtWpntArray`).

## 2. Not ported

Marker construction lives in the node (section 7). The crate provides what it needs:
`StepOutput::state_marker_xy`, `StateType::marker_color`, `raceline_mean_xy` and `low_voltage`.

I also left out code that has no effect on behaviour, which goes beyond "only debug markers and
plots". The team lead accepted this provided it is listed here:
- `ot_splinification`, `mincurv_splinification` and their spline attributes. They are written but
  never read, and `mincurv_splinification` has no caller.
- `graphbased_wpts_cb`, `frenet_planner_cb`: no subscription creates them. `gb_wpnts_arr` is never read.
- `get_traling_target`, `check_ot_cloest_target`: no caller.
- The unused `threshold_deg=None` path of the heading check, and `threshold_m` of `_check_getting_closer`.
- Attributes never read: `gb_max_idx`, `previous_index`, `obstacle_was_here`, `side_by_side_threshold`,
  `emergency_break_d`, `last_valid_*`, `recovery_closest_*`, `need_start_traj`, `splini_ttl_counter`,
  `opponent`, `frenet_wpnts`.

`cargo clippy -p unicorn-state-machine --all-targets --no-deps` reports nothing and `cargo fmt` is
applied, now that both are installed. Clippy found one issue, in `set_param`, and it is fixed. Compiler
warnings: 0.

## 3. Verification

### Method

`baseline/gen_unicorn_state_machine_fixtures.py` runs the original node. Its stubs cover `rclpy`, the
message modules and `ament_index`. The planner yamls, `racecar_f110.ini`, the CSVs, `transforms3d` and
`calc_vel_profile` are real, and the global waypoints are map `f`. Scenarios are open-loop data: the
car and obstacles follow a script, and planner outputs are synthetic lateral offsets of the raceline.
`tests/parity.rs` replays the same events.

Compared on every tick:
- Previous state, published state, final source.
- The transition's raw `(state, src)` and its **return site**. Python's site is the line of the
  innermost `return` in `state_transitions.py`, captured with `sys.settrace`.
- Overtaking and trailing target ids, `/ot_section_check` calls, low voltage, the `/save_start_traj` publish.
- TTL, FTG and grace counters and thresholds, static mode, the recovery freeze.
- Local waypoints, with tolerances below.

The debug snapshot (cache ages, `reinit_count`, slice indices, per-obstacle free-check branches) is
compared on every tick of the scripted scenarios and every 8th tick of the random ones. The snapshot
omits free-check records for the avoidance caches; those are checked only through the decisions they
cause.

### Tolerances

| Quantity | Tolerance | Measured |
|---|---|---|
| State, source, site, ids, counters | exact | 0 mismatches |
| Local waypoints, all fields except `ax_mps2` | bit-exact (FNV-1a over `f64` bits) | 0 mismatches |
| `ax_mps2` | 1e-9 m/s² | max error 8.88e-16 |
| Velocity-seam inputs: `kappa`, `v_start`, `v_end`, safety factor | exact | 0 mismatches |
| Velocity-seam input: `el_lengths` | 1e-12 m | within tolerance |
| Debug snapshot numbers | half a unit of the rounding the original applies | 0 mismatches |

`ax_mps2` and `el_lengths` have tolerances because they differed in the last bits on the first run:
every velocity call flagged `el` as different while `kappa` and speeds matched. The likely cause is
`np.linalg.norm` using a BLAS dot product. I did not confirm that cause; the observed effect is at
most 8.88e-16 m/s² on `ax`.

### Scenarios

| Scenario | Ticks | Exercises |
|---|---:|---|
| `start` | 420 | START entry through `save_start_traj` and loopback, hold, run off the tail, blocked by an obstacle, LOSTLINE, recovery exit |
| `gb_lostline_recovery` | 330 | GB_TRACK, LOSTLINE, RECOVERY, return; the 0.4 m vs 0.05 m thresholds |
| `trailing_ftg` | 280 | TRAILING, FTG timer to FTGONLY, hold, exits to GB_TRACK and RECOVERY |
| `overtake` | 340 | TRAILING, OVERTAKE, enemy hold, TTL hold, exit, recovery, GB_TRACK |
| `static_obstacle` | 255 | Static overtake (no OT sector needed), beyond-path block, too fast for static mode |
| `sectors_force` | 236 | FTG zone, live sector events, `force_GBTRACK`, low voltage, live parameters, `save_params` yaml |
| `blended_gate` | 175 | The fix in commit 8a5eb2a |
| `prediction`, `prediction_window` | 210 | Prediction branches; opponent placed exactly at the ttc/tt0 window edges |
| `stale_caches` | 1695 | Hysteresis and killing timers, cache expiry, frozen tail, NaN obstacle fields, a rescaled global message |
| `rare_edges` | 1840 | Killing timer in RECOVERY, dynamic-to-static takeover, degenerate planner paths, unused inputs |
| `graph_based` | 45 | Fixed-line branch of `Overtaking`, callback driven directly |
| `nan_pose` | 6 | Python raises `ValueError`; Rust returns `StepError::NonFinitePose` |
| `fuzz_1`, `fuzz_2`, `fuzz_3` | 15414 | Seeded random inputs |

**Total: 21,245 ticks compared, 0 mismatches**, plus the one `nan_pose` tick where Python raises and
Rust returns an error. `save_params` output matches the yaml Python wrote, compared as parsed values.

**The recent fix** ("gate OT-blended recovery to post-OVERTAKE window"): the generator asserts on the
Python output that the first recovery source while trailing with OVERTAKE never entered is the plain
path, and that the blended path is used inside the grace window after OVERTAKE. Removing the gate from
the Rust port gives 92,603 mismatches.

### Transition coverage

61 of 62 statically possible (previous state, return site) pairs were exercised. The Rust run hit each
pair the same number of times as Python; `coverage.json` holds the counts, and the test asserts this.
`·` marks a pair that the code cannot produce; `0` marks one it can produce on paper but was not hit.

| from \ return site | GB_TRACK | RECOVERY | TRAILING | OVERTAKE | START | FTGONLY |
|---|---:|---:|---:|---:|---:|---:|
| REC_HOLD | · | 3017 | · | · | · | · |
| TR_FTG | · | · | 26 | · | · | · |
| OT_HOLD_ENEMY | · | · | · | 662 | · | · |
| OT_HOLD_TTL | · | · | · | 275 | · | · |
| START_HOLD | · | · | · | · | 1931 | · |
| FTG_GB | · | · | · | · | · | 12 |
| FTG_REC | · | · | · | · | · | 4 |
| FTG_OT | · | · | · | · | · | 4 |
| FTG_HOLD | · | · | · | · | · | 2292 |
| NO_GB | 2884 | 7 | 14 | 2 | 2 | 9 |
| NO_REC | 12 | 0 | 3 | 5 | 1 | 3 |
| NO_LOST | 909 | 15 | 8 | 1 | 7 | 6 |
| OB_GB | 1361 | 2 | 15 | 1 | 3 | · |
| OB_REC | 4 | 136 | 5 | 1 | 1 | · |
| OB_OT | 15 | 1 | 20 | 1 | 2 | · |
| OB_TR_CLOSE | 36 | 2 | 2278 | 11 | 7 | · |
| OB_TR_REC | 3 | 6 | 1142 | 6 | 3 | · |
| OB_TR_GBFREE | 9 | 1 | 591 | 3 | 4 | · |
| OB_TR_GBBLOCKED | 8 | 1 | 1139 | 6 | 7 | · |


Transitions decided outside the table, plus entries into START (all 18 combinations hit):

| from | force_GBTRACK | only-FTG zone | START via `/save_start_traj` |
|---|---:|---:|---:|
| GB_TRACK | 935 | 9 | 29 |
| RECOVERY | 1 | 2 | 1 |
| TRAILING | 4 | 5 | 10 |
| OVERTAKE | 1 | 1 | 1 |
| START | 6 | 13 | 2 |
| FTGONLY | 3 | 1323 | 15 |


**Not exercised:**
- `RECOVERY → NO_REC`. I believe it is infeasible, by reading the code: RECOVERY on the previous tick
  means the cache is frozen. With no obstacles the free check is true, so leaving the hold means
  `_check_availability` was false, and with a frozen cache that requires the same
  `is_init and on_spline` that `NonObstacleTransition` tests. This is an argument, not a proof by
  execution, and no scenario reached it.
- `ATTACK` as a previous state: no code assigns it. `tests/units.rs` covers the Rust arm by setting it.

Line coverage from the Python tracer: `state_transitions.py` 77/77, `states.py` 12/12,
`state_machine_node.py` after `__init__` 708/782. The node's uncovered lines are:
- the code listed in section 2
- the `measure` latency path and marker colours
- the `save_params_to_yaml` exception handlers
- lines 964, 1001, 1028, 1216-1217 and 1291 (see 5.6)

### Do the tests catch errors?

They were run with 21 bugs injected into the Rust port, including the blended gate, off-by-one TTL and
FTG, a removed FTG edge, swapped overtake check order, the dropped side-effecting GB check, and a
wrong recovery safety factor. On the first pass 3 survived: the prediction window ignored, a wrong
`tt0`, and the global list refresh dropped. That was a real gap, so I added `prediction_window` and a
rescaled global message. On the final fixtures all 21 are caught. A wrong `ttc` is caught only by
`fuzz_3`, and the wrong safety factor only by the seam's input check.

### Results

- `cargo test --release -p unicorn-state-machine`: parity 1 passed, units 14 passed, velocity 1 passed.
- `GlobalplanVelocity` against every `calc_vel_profile` call recorded from the original (`tests/velocity.rs`):
  875 calls, max |vx error| 4.44e-16 m/s, tolerance 1e-9.
- `/state_machine/debug` JSON (`DebugSnapshot::to_json`) equals the JSON Python published, same keys and
  same rounded values, except that NaN is `null` here and a bare `NaN` in Python.
- `/state_marker` position and colour match Python within 1e-9, checked once per state per scenario.
- The same tests pass in the debug profile, so with overflow checks on.
- `tests/units.rs` covers cases with no golden: `NotReady`, short global paths, NaN in paths and odom,
  zero track length and spacing, declared parameter ranges, sector and ini loading, stable buffer
  capacity. These assert no panic and the stated result; they are not compared with Python.

### Unverified

- The parity comparison ran without ROS. Section 7 covers what the node's smoke test confirmed; executor
  ordering and timer jitter were not compared with the original.
- No closed-loop run. Planner paths are synthetic, so real planner output may reach states in different
  proportions. Every transition is covered, but not with realistic data.
- The parity test replays recorded `calc_vel_profile` output, so its local waypoints do not exercise
  the Rust planner. `tests/velocity.rs` checks that planner separately, per call; there is no end-to-end
  comparison with it in the loop.
- `set_param` enforces declared ranges but not rclpy's `step` check. The ranges themselves were not
  compared with rclpy, because the stub does not enforce them.
- Only `nan_pose` confirms a Python crash against a Rust error. The other crash paths in 5.9 are from
  reading the code.

## 4. Measured improvements

Per-tick time of `loop()` and `step()` only, on identical event streams, 21,240 ticks (all scenarios
except `nan_pose`), 5 runs each, pinned to core 7. Load average was 34-38 on 32 cores because other
builds were running, so the Python numbers in particular carry noise; the spread across runs is shown.
The Rust rows were re-measured on the final crate (load average about 35); the Python rows are from the
earlier run on the same inputs, since the original did not change.

| Measurement [µs per tick] | mean | p50 | p99 | max |
|---|---:|---:|---:|---:|
| Python, full `loop()` with stubbed publishers | 371-430 | 312-339 | 555-617 | 74,972-169,221 |
| Rust, debug snapshot on | 0.98-1.02 | 0.26-0.29 | 22.0-23.2 | 47-51 |
| Python, no debug JSON or markers | 31-38 | 21-25 | 176-227 | 1,513-47,980 |
| Rust, debug snapshot off | 0.94-0.97 | 0.22-0.25 | 21.9-23.3 | 48-54 |

Compare the rows with care:
- **Closest comparison: the two "off" rows.** Both exclude debug and markers. Rust is about 32-40x
  faster at the mean, about 90-110x at p50, and about 8-10x at p99.
- The "full" rows are not like for like. Python builds markers and a JSON string, while Rust builds a
  struct and no markers or JSON.
- Neither side includes real publishing. Python's real cost with rclpy would be higher by an amount I
  did not measure, and the Rust node layer will add its own.
- Both budgets are well inside the 12.5 ms tick at 80 Hz, except Python's worst single ticks of 75-169
  ms in full mode. I did not investigate their cause, and load may contribute.
- Callbacks are not compared, because the seam replays velocity results instead of computing them.
- I did not profile what sets the Rust p99 of about 22 µs.

Reproduce:
```
OPENBLAS_NUM_THREADS=1 taskset -c 7 baseline/.env/bin/python baseline/gen_unicorn_state_machine_fixtures.py --timing 5 --timing-out /tmp/py.json
OPENBLAS_NUM_THREADS=1 taskset -c 7 baseline/.env/bin/python baseline/gen_unicorn_state_machine_fixtures.py --timing 5 --bare --timing-out /tmp/py_bare.json
CARGO_TARGET_DIR=target/unicorn-state-machine cargo build --release -p unicorn-state-machine --example tick_timing
taskset -c 7 target/unicorn-state-machine/release/examples/tick_timing 5
taskset -c 7 target/unicorn-state-machine/release/examples/tick_timing 5 --no-debug
```

## 5. Bugs found in the original

Paths are relative to `state_machine/state_machine/`. Behaviour is preserved unless stated. Decisions
for the user are marked.

**1. The heading check does not check heading (`fix_heading_check`, section 8).** `state_machine_node.py:766`:
`_check_close_to_raceline_heading(20)` returns `abs(cur_d) < deg2rad(20)`. Every caller ANDs it with
`abs(cur_d) < 0.05`, so `close_to_raceline` is exactly `abs(cur_d) < 0.05`. Failing input: `d = 0` with
the car 90° off the raceline counts as close, so RECOVERY exits to GB_TRACK whatever the heading. The
path that reads heading (`:764`) has no caller, and it does not wrap the angle either. As a result yaw
is never used. *Decision for the user: this is the one most likely to affect driving.*

**2. FTGONLY publishes the raceline.** `states.py:42` says no waypoints are generated and returns `[]`,
but the safety net at `state_machine_node.py:1660` then fills in GB_TRACK waypoints and sets the source
to GB_TRACK. So `src` is never FTGONLY in output. Measured: the safety net fired on 2,318 ticks, all of
them FTGONLY, and for no other source. Whether this is harmful depends on the controller.

**3. Unreachable or inconsistent transitions** (surfaced by the exhaustive matches):
- **ATTACK is unreachable.** No code returns or assigns it, yet it has a table entry, FTG counter logic
  and a marker colour.
- **LOSTLINE is never published.** It is mapped to GB_TRACK before publishing (`:1666`), so only the
  debug JSON shows it. The table has no LOSTLINE entry, which would raise `KeyError`, but the mapping
  prevents that.
- **`state_transitions.py:167-170`:** both arms return `(TRAILING, GB_TRACK)`. The `if` still matters
  because the free check sets the trailing target, so simplifying it would change behaviour. Removing
  it in the port produced 7,606 mismatches.
- **`state_transitions.py:138`:** the comment says "Overtake takeover always wins", but a fresh, free
  recovery path returns at `:158` first. Only the hold path defers to overtaking. Pinned by
  `fresh_recovery_beats_a_possible_overtake`.
- **No edge FTGONLY → TRAILING.** With an obstacle ahead and nothing free, FTGONLY holds indefinitely.
- **START can be entered from any state**, with no guard, by any `/save_start_traj` message, using a
  candidate path of any age. Observed from all 6 states, including OVERTAKE.

**4. Tunables that do nothing.**
- `lateral_width_gb_m` and `lateral_width_ot_m` (both 0.3) are exposed in rqt and saved to yaml, but the
  free checks read the planner yamls (0.15, 0.2, 0.1). Also unread: `splini_hyst_timer_sec`, `splini_ttl`,
  `pred_splini_ttl`, `overtaking_horizon_m`, `emergency_break_horizon`.
- `WaypointData.update_param` runs once (`state_machine_node.py:89`), so `<planner>.<key>` live changes
  have no effect.
- Live `n_loc_wpnts`, `track_length` and `volt_threshold` reach only the params object.
- Sector `start` and `end` do not update live; only the flags do (`:509-525`).

*Decision for the user: an operator tuning `lateral_width_*` sees no effect.*

**5. Live `rate` is applied inconsistently.** `state_machine_params.py:270` updates the params object
and the timer but not `node.rate_hz`. Setting `rate` to 40 from 80 then gives an FTG threshold still
based on 80 and a grace window still 40 loops, so both durations double in real time. A later
`overtaking_ttl_sec` does use 40. The parity test checks these thresholds.

**6. Defensive code that I could not reach:** `state_machine_node.py:964`, `:1001`, `:1216-1217`, `:1291`
were hit on no tick. Each needs a source whose cache is uninitialized, and every path to those sources
first requires `is_init`. The comment at `:960` says an uninitialized OT or recovery cache reads as
blocked, while the code does that only for OT. Line 1028 is also uncovered, and I did not analyse it.

**7. Latent problems, not triggered on map `f`:**
- `:155` hard-codes `waypoints_dist = 0.1` while `wpnt_dist` is measured (0.09994 on map `f`). Measured
  index error on map `f`: 0 across all 777 waypoints. A map with a different spacing would pick wrong
  waypoints and sector bounds.
- `:1483` refreshes the global `list` but not `array`. A global message of another length could raise
  `IndexError` in the prediction branch. The port returns `d = 0` there instead (code-reading only).

**8. Smaller inconsistencies.**
- `:257` inverts `use_force_trailing` at start-up, while `state_machine_params.py:306` sets it uninverted
  live. Nothing reads `force_trailing`, `fail_trailing`, `merger` or `ego_prediction`.
- `:778` `_check_getting_closer` ignores `threshold_m` (callers pass 10.0 and 7.0) and looks only at the
  first obstacle in the list, not the nearest.
- `:1258` recovery's global fill has no `+1`, unlike the avoidance and start paths, so it repeats an index.
- Free checks wrap gaps with `max_s`, others with `track_length`.
- The `:1590` comment says 1 s; the code uses 2.0.
- Obstacles and predictions never expire if their publishers stop. The interest filter uses `cur_s` at
  message arrival.

**9. Crashes in the original, handled without a panic in the port** (**fixed**, as `PORTING.md` requires):
- Non-finite `cur_s`: `int()` raises and kills the node. Rust returns `StepError::NonFinitePose`
  (verified against Python by `nan_pose`).
- Global message with fewer than 3 points: `IndexError`. Rust returns `InputError` and keeps prior state.
- `num_ot_points == 0` in the fixed-line branch: `ZeroDivisionError`. Rust treats it as "no path".
- `stamp is None` in `_check_availability`: `AttributeError`, though I found no path that reaches it.
  Rust returns false.
- `calc_vel_profile` raising: Rust keeps the planner's speeds.
- `rate` outside 1-200 at start-up: Rust returns an error.

On map `f` as shipped, all overtake sectors have `ot_flag: false` and there are no FTG zones, and
`ftg_active` is false in the yaml. So in that configuration only static overtaking can start and
FTGONLY cannot be entered. This is configuration, not a bug, but it limits what a default run exercises.

## 6. Follow-ups for the ROS 2 node layer

Node name `state_machine`, with `allow_undeclared_parameters=True` and
`automatically_declare_parameters_from_overrides=True`. Timer: `step()` at `rate` Hz (80 in the yaml).
On a `rate` update, change the timer period. `step` returns `StepError::NotReady` until odom, global
and overtaking waypoints have arrived, which replaces the blocking wait in `__init__`.

**Subscriptions** (all `QoSProfile(depth=10)`):

| Topic | Type | Method | Condition |
|---|---|---|---|
| `/car_state/odom` | `Odometry` | `odom_cb` (convert quaternion to yaw) | always |
| `/car_state/odom_frenet` | `Odometry` | `frenet_pose_cb` (x=s, y=d, vx=vs) | always |
| `/global_waypoints_scaled` | `WpntArray` | `glb_wpnts_cb` | always |
| `/global_waypoints` | `WpntArray` | `glb_wpnts_og_cb` | always |
| `/global_waypoints/overtaking` | `WpntArray` | `overtake_cb` | always |
| `/planner/recovery/wpnts` | `WpntArray` | `recovery_wpnts_cb` | always |
| `/planner/ot_blended_recovery/wpnts` | `WpntArray` | `ot_blended_recovery_cb` | always |
| `/tracking/obstacles` | `ObstacleArray` | `obstacle_perception_cb` | always |
| `/opponent_prediction/obstacles_pred` | `PredictionArray` | `obstacle_prediction_cb` | always |
| `/mpc_controller/ego_prediction` | `PredictionArray` | `ego_prediction_cb` | always |
| `/planner/start_wpnts` | `OTWpntArray` | `start_wpnts_cb` | always |
| `/save_start_traj` | `Bool` | `save_start_traj_cb` | always; ignores the value |
| `/planner/avoidance/otwpnts` | `OTWpntArray` | `avoidance_cb` | `ot_planner` in spliner, sqp, lane_change |
| `/planner/avoidance/static_otwpnts` | `OTWpntArray` | `static_avoidance_cb` | sqp, lane_change |
| `/planner/avoidance/merger` | `Float32MultiArray` | `merger_cb` | sqp, lane_change |
| `/opponent_prediction/force_trailing` | `Bool` | `force_trailing_cb` | sqp, lane_change |
| `planner/avoidance/fail_trailing` (relative) | `Bool` | `fail_trailing_cb` | sqp, lane_change |
| `/vesc/sensors/core` | `VescStateStamped` | `vesc_state_cb(state.voltage_input)` | `sim` false |

Callbacks that compare against the clock take `now`. Use the original's `sec + nanosec * 1e-9`.

**Publications:**

| Topic | Type | Depth | From |
|---|---|---:|---|
| `behavior_strategy` | `BehaviorStrategy` | 1 | `state`, `local_wpnts`, targets, `need_vel_planner` |
| `local_waypoints` | `WpntArray` (frame `map`) | 1 | `local_wpnts` |
| `state_machine` | `String` | 1 | `state.as_str()` |
| `/ot_section_check` | `Bool` | 1 | Each entry of `ot_section_checks`; may be 0 or more per tick |
| `/save_start_traj` | `Bool` | 1 | When `publish_save_start_traj`. The node receives its own message |
| `/state_machine/debug` | `String` (JSON) | 10 | `debug`; round as the original does |
| `/state_machine/latency` | `Float32` | 10 | If `measure`: `1 / step duration` |
| `local_waypoints/markers` | `MarkerArray` | 10 | Optional, see section 2 |
| `/state_marker`, `/state_machine/trailing_target`, `/state_machine/overtaking_target` | `Marker` | 10 | Optional |
| `/emergency_marker` | `Marker` | 5 | When `low_voltage`: "BATTERY TOO LOW!!!" |

**Parameters:** load with `StateMachineParams::from_ros_yaml`, `PlannerSet::load_dir(state_machine share
/config/planners)`, `VehicleParams::load(stack_master share/config/<racecar_version>/racecar_f110.ini)`
(fall back to `VehicleParams::default()` and `velocity: None` if missing, as the original does), and
`Sectors::load_map_dir(stack_master share/maps/<map>)`.
- Forward on-set events to `set_param`, which returns an error for out-of-range values.
- Reset `save_start_traj` and `save_params` to false after acting on them. When `save_params_requested`
  is set, call `save_params_to_yaml(stack_master share/config/state_machine_params.yaml)`.
- Forward parameter events of `speed_sector_tuner` and `ot_sector_tuner` to `sector_param_event`.
- `GlobalplanVelocity::load(stack_master share/config/<racecar_version>)` implements the velocity seam.

Handle `step` errors: on `NonFinitePose`, decide whether to skip the tick or stop. The original dies here.

Fixtures total about 43 MB in `baseline/fixtures/state_machine/`; `gen_unicorn_state_machine_fixtures.py`
regenerates them in about 40 s.

## 7. ROS 2 nodes

| Executable | Source | Node name | Timer |
|---|---|---|---|
| `state_machine` | `ros/src/bin/state_machine.rs` | `state_machine` | wall timer at `rate` Hz; a live `rate` change replaces the timer |

Topics, types and depths are the tables in section 6, confirmed against the source. All QoS is copied
from the original: reliable, volatile, keep-last with the listed depth. `/parameter_events` uses the
parameter-events profile (reliable, volatile, depth 1000) as `ParameterEventHandler` does. Because the
subscriptions are volatile and reliable like the original's, they match the same publishers: peers
such as `sector_tuner` and `ot_interpolator` publish with `depth=10` defaults, and `/state_marker`
matches `lap_analyser`'s `depth=10` subscription.

**Marker used as data:** `/state_marker` is read by `lap_analyser` (`marker_cb` takes its pose). It is
published every tick whatever `markers` says. `/ot_section_check`, `/state_machine/debug` and
`/save_start_traj` are not markers and are always published as well.

**Controlled by `markers` (default true):** `local_waypoints/markers`, `/state_machine/trailing_target`,
`/state_machine/overtaking_target`. `/emergency_marker` is the operator's battery warning and is published
whatever `markers` says.
- `local_waypoints/markers` is simplified to `DELETEALL` plus one `LINE_STRIP`, because RViz is its only
  reader. The original draws one sphere per waypoint with `z` = speed, so that speed display is gone.

**Parameters:** every name in `state_machine_params.py` plus `markers`, and `<planner>.<key>`, which
override the planner yamls. All are declared so they can be listed. `--params-file` and `-p` work as for
the original. Packages are found through `AMENT_PREFIX_PATH`, the same lookup as
`get_package_share_directory`. A missing `state_machine` package with no `<planner>.<key>` overrides
exits with a clear error; a missing `racecar_f110.ini` falls back to defaults with no velocity
replanning, as the original does; a broken one exits. Out-of-range values are refused through the
set-parameter service, as rclpy's descriptors refuse them.

**Smoke test** (docker, `ROS_DOMAIN_ID=12`, CycloneDDS): 82/82 checks passed, driven by an rclpy script
against the release binary, with the real planner yamls, CAR vehicle files and map `f` waypoints, and
copies of the parameter and sector yamls in a temporary `AMENT_PREFIX_PATH`. It confirmed:
- 79.5 Hz at `rate` 80, 40.0 Hz after a live change to 40, 80 Hz after changing back.
- States reached over real topics: GB_TRACK, TRAILING, OVERTAKE, RECOVERY, FTGONLY (via `/parameter_events`
  on a sector flag), START (`save_start_traj` parameter, then the node's own `/save_start_traj` message),
  and `force_GBTRACK`.
- `/local_waypoints` with 80 points in frame `map`, `/behavior_strategy` with its trailing target,
  `/ot_section_check`, `/state_machine/debug` parsing as JSON, `/state_machine/latency`.
- The real velocity planner replacing speeds on an avoidance path that came in at 1.2345 m/s.
- `/state_marker` published with `markers:=false` and RViz markers absent; line and target markers present
  otherwise.
- `save_params` writing the yaml and both buttons resetting to false; an out-of-range `ftg_timer_sec`
  refused and not stored; a parameter absent from the yaml being listed and settable.
- Surviving a 1-point global path (logged), NaN frenet s (logged twice in about a second, so throttled) and
  empty planner paths.
- Exit with a clear error when the planner config cannot be found.
- **Low voltage, end to end.** With `sim:=false`, `markers:=false`:
  - A message on `/vesc/sensors/core` at 10.5 V produced `/emergency_marker` on every tick (200 messages in
    2.5 s). Text, type, id, frame, colour, scale and position (mean of the raceline) are as in
    `publish_not_ready_marker`.
  - `VOLTS TOO LOW, STOP THE CAR` was logged at about 1 Hz (3 lines in about 2.7 s).
  - The car kept driving, as in the original: 80 local waypoints still published.
  - At 12 V, and at 11.0 V (equal to the threshold, which is not below it), no warning.
  - With `sim:=true` there is no subscription and a 10.5 V message has no effect.
- **The seven previously unexercised topics**, each with a message:
  - `/planner/avoidance/static_otwpnts`: drove OVERTAKE in static mode; waypoint fields came through to
    `/local_waypoints` and the real planner replanned the speeds.
  - `/planner/ot_blended_recovery/wpnts`: selected as the recovery source during OVERTAKE, shown by
    `recovery.topic_s` in the debug JSON.
  - `/opponent_prediction/obstacles_pred`: `id` selected the `dyn/pred` branch, and `pred_s` and `pred_d` gave
    the expected `free_dist` of 0.25. `dt` reached the node but no check depends on its value over ROS.
  - `/mpc_controller/ego_prediction`, `/planner/avoidance/merger`, `/opponent_prediction/force_trailing`,
    `planner/avoidance/fail_trailing`: nothing in the node reads these, so their values can be seen only in
    new debug-level log lines, which showed them correct. Each publisher matched the node's subscription.

**Not exercised or left out:**
- `use_sim_time` is not honoured. The clock is `ClockType::RosTime` without the `/clock` source, as in
  `controller_manager`. The stack's launch files do not set it to true for this node.
- Not run against the real peer nodes, in closed loop, or on the car. The peers were simulated by the script.
- `/vesc/sensors/core` was tested only with a script publisher, not with `vesc_driver` or a real VESC. That
  driver publishes `sensors/core` with `QoS{10}`, reliable and volatile, which the subscription matches
  by inspection of its source.
- Of the prediction message, only `id`, `dt`, `pred_s` and `pred_d` are used. The other fields are converted
  and were seen in the `ego_prediction` debug log, but nothing depends on them.
- Parameter ranges are enforced, but descriptors (rqt sliders and ranges) are not advertised: r2r's
  `Parameter` has no field for them.
- Added log lines: debug level only, for the four inputs nothing reads. The original has none of these.
- Dropped log lines: per-tick debug and throttled messages such as the FTG counter, `free_dist` and "FREE
  False". Kept: low voltage, FTGONLY sector, parameter changes, and everything the original would crash on.

## 8. Fixes

Flags live in `StateMachineParams` (`crates/unicorn-state-machine/src/params.rs`). With all flags off the
parity test passes unchanged, with no parity test or fixture edited: 21,245 ticks, 0 mismatches.

| Flag | Defect | What changed | Test | Measured before and after | Known risk |
|---|---|---|---|---|---|
| `fix_heading_check` | `state_machine_node.py:766` compares `abs(cur_d)`, not the heading, with 20 degrees | `close_to_raceline` also requires the wrapped error between odom yaw and the raceline's `psi_rad` at the original's waypoint index to be below 20 degrees | `tests/fixes.rs` | Failing input (RECOVERY with a live path, `d = 0`, 90 degrees off): off exits to GB_TRACK, on stays in RECOVERY. See below for recorded inputs | See below |

**How to set it:** `StateMachineParams::fix_heading_check`, ROS parameter `fix_heading_check` (`-p
fix_heading_check:=true` or the parameter file), default `false`, read at startup. A runtime change is
refused by the set-parameter service.

**What the tests pin:**
- Threshold: 19.9 degrees is close and 20.1 is not, on both sides.
- Wrapping across the +-pi seam. It matters: `psi_rad` on map `f` ranges from -3.141 to 3.138, so the
  raceline crosses the seam, and the original's unused unwrapped path would misread it. `psi_rad` is the
  raceline tangent on map `f`: median difference 0.001 degrees, worst 1.85.
- A NaN yaw counts as not close, without panicking.
- A real ROS run: 90 degrees off stays in RECOVERY with the flag on and exits with it off, and on the flag
  on run it exits once aligned. `/state_machine/debug` shows `close_to_raceline` false.

**Measured on recorded inputs**, same inputs on both settings:

| Input | Result |
|---|---|
| All 21,245 fixture ticks | 0 state differences, 0 path differences |
| `closed_loop_golden.json` (original controller and simulator, map `f`, no obstacles, 180 samples) | 134 samples with `abs(d) < 0.05`, 0 of them called not close; max heading error 4.1 degrees |

Neither shows the fix is better for racing. The scripted fixture car always points along the raceline, so
the fixture row shows only that aligned input is unaffected. The lap is a time trial at 180 sparse samples
in simulation; it says a clean lap stays far from the threshold, not how a real car behaves in a slide.
Closed-loop racing has not been measured with the flag on.

**What the fix cannot be sure of, and its limits:**
- It changes every state that reads this check, not only RECOVERY: TRAILING, OVERTAKE, START and FTGONLY.
- Known cost: on the line, more than 20 degrees off, with an obstacle in the interest horizon and a clear
  raceline, TRAILING no longer goes to GB_TRACK and keeps trailing (`other_states_read_the_same_check`). So a
  brief slide near another car can mean more time trailing.
- It does not guarantee the car stays out of GB_TRACK when misaligned. If recovery cannot be sustained, the
  car goes to GB_TRACK as before, and GB_TRACK's own check reads only `abs(d) < 0.4`
  (`without_a_recovery_path_the_car_still_reaches_gb_track`).
- RECOVERY can hold longer, but not forever: the frozen path still lapses at its tail or the 10 s timer.
- 20 degrees comes from the code's argument, not from any tuning. On a real car it depends on yaw estimate
  quality, and odom and frenet messages are not synchronised.

### Not fixed: `/save_start_traj` entering START from any state

No `fix_start_guard` was added, because I could not define a safe rule from the code:
- **No state distinguishes a legitimate press.** A car waiting on the grid can be in any state: TRAILING
  with an opponent ahead, RECOVERY or LOSTLINE when off the raceline (start paths exist for this case), or
  OVERTAKE, since static overtaking needs only `cur_vs < 3`, a closing obstacle and a free static path. A
  rule such as "not from OVERTAKE" would refuse a real launch.
- **A speed rule would be invented.** Nothing in the code says START needs a standstill, or gives a threshold.
- **A guard in this node alone leaves the system inconsistent.** `controller_manager` arms `boost_mode` and
  `start_spline_node_v2` clears its clicked poses on the same message, and neither would know the state
  machine refused it.
- **The harm is already limited.** The only publisher in the stack is this node's own `save_start_traj`
  button, so a press is an operator action. `StartTransition` then checks the path on the next tick: a press
  away from the path lasts one tick (`start_press_off_the_start_path_lasts_one_tick`), and an obstacle on the
  path also exits START.

What remains: a press with the car on a stale candidate path mid-race does enter START, and that candidate
never expires. If this should be guarded, *decision for the user:* a standstill rule would be the simplest,
with a threshold you choose, and it should cover the controller and the spline node as well.

### Decision for the user: low voltage does not stop the car

Below `volt_threshold` the node logs `VOLTS TOO LOW, STOP THE CAR` once a second and publishes
`/emergency_marker`, and nothing else changes: state, waypoints and speeds continue, as in the original
(`state_machine_node.py:1599-1603`). The smoke test confirmed the port does the same at 10.5 V. I added no
stop, as instructed. The log says stop, but only an operator watching it can act on it. Whether to slow or
stop automatically, and at what voltage given that voltage sags under load, is for you to decide.

