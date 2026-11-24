# Algorithm zoo — stage 2

Stage 2 adds five things:
- **Detector slot** with three detectors and detection metrics against sim ground truth (§2).
- **The full UNICORN stack as a zoo driver**, run with no fixes and with the recommended fix set (§3).
- **Kinematic MPC** on the Clarabel QP solver (§4).
- **Head-to-head racing** and the k = 0.9 opponent (§5).
- **Tuning on held-out seeds and tracks**, kept apart from the leaderboard (§6).

Results are in `results/zoo/stage2/`:

| Directory | Contents |
|---|---|
| `leaderboard/` | 2200 episodes |
| `detection/` | 360 episodes |
| `h2h/` | 400 races |
| `tuning/r1`, `tuning/r2` | 630 tuning episodes |

Each directory has `records.jsonl`, `summary.csv`, `summary.md`, `h2h.json` and `leaderboard.html`. To reproduce, run `zoo/tune_stage2.sh` and `zoo/run_stage2.sh`.

**Existing crates are unchanged.** No accessors were added. The parity tests still pass: `cargo test -p unicorn-sim -p unicorn-stack -p unicorn-control` ran 36 tests, all ok.

## 1. What changed

### New code
- `crates/unicorn-zoo/src/detectors/{mod,oracle,dbscan,abd_kf}.rs`
- `crates/unicorn-zoo/src/controllers/mpc.rs`
- New crate `crates/unicorn-zoo-stack/`: `src/{lib,config,planner,controller}.rs` and `tests/build.rs`. It is the full stack as a driver and depends on the stack's crates read-only.
- `zoo/tune_stage2.sh`, `zoo/run_stage2.sh`, `zoo/score_tuning.py`, `zoo/condense.py`. The Python scripts only read the CSV results.

### Interface changes in `unicorn-zoo`
- **`Obs`**: new `truth: &[TruthObject]`, the sim's other cars and boxes. Only the oracle detector and the bench metrics read it.
- **`SlotCtx`**:
  - `prior_map`: the map without the scenario's obstacles;
  - `track_dir`: `stack_master/maps/<name>` for stack tracks.
- **`LocalPlan`**: new `behaviour: Option<Behaviour>`. It carries the state machine's state name, the trailing target, a sequence number, a boost request and the planner's Frenet odometry.
- **`Driver::Stack`**:
  - now actually runs its detector each tick and passes the output to the planner and controller as `obs.obstacles`;
  - new methods `with_detector`, `detections` and `plan`;
  - `Diagnostics` gains `error`, reported by planners and controllers that could not start.
- **Registry**: `"detector"` is accepted on every stack driver, as a name or an object. Added the drivers `mpc` and (through `unicorn_zoo_stack::build_any_driver`) `unicorn`.
- **MPPI default**: `w_lat` 8 → 4, from the tuning in §6.

### Bench changes
- **Default scan is now 2160 beams**, the stack's own. The ABD+KF tracker's field-of-view check assumes 2160 beams. Stage 1 used 1080, so stage 1 and stage 2 numbers are not directly comparable. FTG, for example, laps faster with 2160 beams.
- **Opponent scenarios** (`opp_k0.5`, `opp_k0.7`, `opp_k0.9`) now run 3 laps (`--opp-laps`). The stack only plans a pass after about one lap of opponent observation (`unicorn-stack-race.md` §4.2).
- **New head-to-head scenario** (`--h2h "a;b;c"`). Labels are separated by `;` because driver labels contain commas.
- **Episodes run on plain threads, not a rayon pool.** In a rayon pool, a worker waiting on MPPI rollouts steals other episodes and inflates tick times; this was already fixed in stage 1.

## 2. Detector slot

| Detector | What | Source |
|---|---|---|
| `abd_kf` | The stack's perception: `unicorn_perception::Detect` (adaptive breakpoint clustering + L-shape fit) feeding `StaticDynamic` (static/dynamic classification + EKF). Both run on a 25 ms timer inside the slot, wired as in race.rs. Parameters: the shipped `opponent_tracker_params.yaml`, embedded. | ForzaETH/UNICORN port (MIT) |
| `dbscan` | Baseline: in-track scan points (more than 0.25 m from walls of the prior map), then DBSCAN (eps 0.25 m, min 4 points), then greedy nearest-neighbour tracking with an α-β filter; static below 0.5 m/s. | Ester et al., KDD 1996; reimplemented |
| `oracle` | Ground-truth cars and boxes from the sim, in the front half-plane within 8 m (the tracker's `dist_infront`), with exact Frenet position, velocity and stable ids. | — |

**Metrics.** These are computed at every control tick against sim ground truth, for objects in front of the ego only. The stack's tracker drops objects behind the car by design, so including them would only measure that choice.
- Targets and detections are matched greedily within 1 m.
- **Precision** is TP / (TP + FP).
- **Recall** is reported at two distance gates, ≤5 m and ≤10 m.
- **RMSE** is computed in s, d and vs.
- **An id switch** is a target matched to a different id than at its previous match.

The oracle's recall at 10 m is below 1.0 only because its range is 8 m.

**Controlled comparison** (`detection/`): MPPI drives every run, and it ignores the detector. So the three detectors see identical scans. 10 seeds per cell; static and k = 0.5/0.7 run 3 laps.

| track | scenario | detector | precision | recall ≤5 m | recall ≤10 m | RMSE s / d [m] | RMSE vs [m/s] | id switches |
|---|---|---|---|---|---|---|---|---|
| f | static_obs3 | abd_kf | 0.998 | 0.82 | 0.46 | 0.05 / 0.05 | 0.00 | 1 |
| f | static_obs3 | dbscan | 0.963 | 0.85 | 0.44 | 0.86 / 0.19 | 0.39 | 0 |
| f | opp_k0.5 | abd_kf | 0.963 | 0.87 | 0.60 | 0.20 / 0.25 | 0.51 | 17 |
| f | opp_k0.5 | dbscan | 0.947 | 0.87 | 0.58 | 0.62 / 0.13 | 0.30 | 16 |
| f | opp_k0.7 | abd_kf | 0.970 | 0.95 | 0.85 | 0.19 / 0.27 | 0.58 | 4 |
| f | opp_k0.7 | dbscan | 0.960 | 0.95 | 0.80 | 0.49 / 0.12 | 0.24 | 6 |
| map_test | static_obs3 | abd_kf | 0.998 | 0.46 | 0.25 | 0.08 / 0.04 | 0.00 | 0 |
| map_test | static_obs3 | dbscan | 0.943 | 0.48 | 0.24 | 0.51 / 0.11 | 0.36 | 0 |
| map_test | opp_k0.7 | abd_kf | 0.992 | 0.85 | 0.74 | 0.18 / 0.29 | 0.52 | 37 |
| map_test | opp_k0.7 | dbscan | 0.990 | 0.76 | 0.64 | 0.51 / 0.13 | 0.62 | 46 |
| Oschersleben | static_obs3 | abd_kf | 0.995 | 0.88 | 0.47 | 0.08 / 0.04 | 0.00 | 1 |
| Oschersleben | static_obs3 | dbscan | 0.978 | 0.89 | 0.43 | 0.56 / 0.08 | 0.35 | 2 |
| Montreal | opp_k0.7 | abd_kf | 0.998 | 0.65 | 0.50 | 0.16 / 0.22 | 0.95 | 49 |
| Montreal | opp_k0.7 | dbscan | 1.000 | 0.65 | 0.38 | 0.61 / 0.16 | 0.46 | 46 |

All 36 cells, including every oracle row (precision 1.000, recall ≤5 m 1.00, RMSE 0), are in `detection/summary.md`.

### Reading the detection results
- **Both real detectors are precise** (0.94–1.00). False positives are rare, at most 0.013 per tick.
- **ABD+KF localises much better along s.** Its s RMSE is 0.05–0.08 m on boxes, against 0.46–0.86 m for DBSCAN.
  - DBSCAN uses the centroid of the visible points, which sits on the near face of the object, plus a lag from the α-β filter.
  - DBSCAN is better in d (0.08–0.19 m vs 0.20–0.29 m on cars) and in vs on moving cars.
- **Recall within 5 m is the weak point for both**, down to 0.46 on map_test static.
  - The losses are boxes that are close and beside the car as it passes. The scan sees them edge-on, ABD+KF's minimum size and point count reject them, and the tracker's FOV test excludes them.
  - It is the same for both detectors, so it is mostly geometry, not the algorithm.
- **Id switches are high in some cells** (37–49 in the k = 0.7 runs on map_test and Montreal). These are runs where the cars keep closing and separating, and the tracker re-initialises the dynamic track.

## 3. The full UNICORN stack as a driver (`unicorn`)

`Driver::Stack { detector, UnicornPlanner, UnicornController }`, built from the stack's own crates. It is race.rs's node graph without the sim side:

| race.rs | `unicorn` driver |
|---|---|
| bridge, scan overlay, virtual opponent, static obstacle manager | the bench's sim: physical boxes in the map, a second sim car |
| detect + tracking (25 ms) | the detector slot (default `abd_kf`, with the tracker `fix_*` flags from the fix set) |
| tracking_merger | same, real tracks only |
| state machine (12.5 ms), recovery (25 ms), start spline / static avoidance / lane change or SQP (50 ms), opp trajectory + GP, prediction (0.1 s), update_waypoints (1 s), sector tuner / OT interpolator (0.5 s), global republisher (2 s) | same nodes and periods, on race.rs's 2.5 ms grid, catching up to `obs.stamp` on each call, in race.rs's order |
| controller_manager + simple_mux (20 ms) | `UnicornController` at the bench's 50 Hz: MAP (FTG in FTGONLY), yaw rate 0 (no IMU in sim), the 12-tick safety stop, commands rounded to `f32` |

Deliberate differences from race.rs:
1. **Global waypoints at t = 0.** The first `/global_waypoints` arrive at t = 0, as if the stack had booted before the start. race.rs waits for its 2 s timer.
2. **Odometry at 50 Hz.** It is delivered once per control tick; race.rs delivers it at the bridge's 80 Hz.
3. **Prior map.** The planners get the map without obstacles. In race.rs the bridge draws the static obstacles into `/map`, so its planners know about them without perception. Here they must come through the detector.
4. **Random starts.** Starts are random points on the centreline, not race.rs's raceline start.

**Configuration** (`unicorn:{...}`):
- `fixes`: `none`, `recommended` (`fix_l1_lateral_limit`, `fix_sector_compounding`, `fix_lap_accumulators`), `all`, or a list;
- `ot_sectors`: `shipped`, or `all`, which flags every overtaking sector as race.rs's `slow_opponent_ot` does. Map f ships with both sectors off;
- `ot_planner`: `lane_change` (default) or `sqp`;
- `detector`;
- `stack_root`.

Only stack maps carry the sector files the stack needs, so the driver runs on `f` and `map_test` only. The bench skips the other tracks and logs that it did.

**`fix_lap_accumulators` has no effect here.** It only changes `lap_analyser`'s statistics, and neither race.rs nor this driver runs `lap_analyser`. It is accepted so the recommended set can be named as written.

### Results (10 seeds per cell; opponent scenarios over 3 laps; cells: completed · mean lap s · crashes wall/car/obstacle · timeouts `t` · mean passes `P`)

| driver | f tt | map_test tt | f static | map_test static | f k0.5 | map_test k0.5 | f k0.7 | map_test k0.7 | f k0.9 | map_test k0.9 |
|---|---|---|---|---|---|---|---|---|---|---|
| `unicorn` (no fixes) | 10 · 20.08 | 10 · 23.79 | 10 · 22.17 | 1 · 25.60 · 4/0/3 t2 | 10 · 35.38 P0.0 | 9 · 43.16 · 1/0/0 | 10 · 25.59 P0.0 | 10 · 31.32 | 10 · 20.38 | 10 · 24.94 |
| `unicorn` recommended | identical | identical | identical | identical | identical | identical | identical | identical | identical | identical |
| `unicorn` OT all | identical to no fixes | identical | identical | identical | **10 · 26.90 P1.0** | 6 · 43.01 · 4/0/0 P0.3 | 8 · 25.78 · 2/0/0 P0.0 | 10 · 31.32 | 10 · 20.38 | 10 · 24.94 |
| `unicorn` OT all + recommended | identical | identical | identical | identical | 10 · 26.91 P1.0 | 6 · 43.01 · 4/0/0 P0.3 | 9 · 25.73 · 1/0/0 | 10 · 31.32 | 10 · 20.38 | 10 · 24.94 |
| `unicorn` + oracle | 10 · 20.08 | 10 · 23.79 | 9 · 22.78 t1 | 0 · 8/0/1 t1 | 10 · 35.40 | 10 · 43.27 | 10 · 25.60 | 10 · 31.34 | 10 · 20.34 | 10 · 24.94 |
| `unicorn` + dbscan | 10 · 20.08 | 10 · 23.79 | 7 · 22.96 · 0/0/1 t2 | 0 · 6/0/0 t4 | 10 · 35.45 | 10 · 43.30 | 10 · 25.64 | 10 · 31.36 | 10 · 20.43 | 10 · 24.95 |
| `map` (bare tracker, for contrast) | 10 · 18.85 | 10 · 22.79 | 0 · 0/0/10 | 0 · 0/0/10 | 0 · 0/10/0 | 0 · 0/10/0 | 0 · 0/10/0 | 0 · 0/10/0 | 0 · 0/10/0 | 0 · 0/10/0 |

### Reading the full-stack results
- **With the real stack, `map` in the static and opponent scenarios now means the actual system.** It handles the static boxes on f (10/10, through static avoidance on its own ABD+KF detections) and never hits the slow opponent: 0 car contacts in all 360 opponent runs of its six configurations. The bare MAP tracker crashed in all of those.
- **The recommended fixes change nothing measurable here, except one cell.** With all OT sectors at k = 0.7 on f there were 1 wall crash instead of 2 (n = 10, not significant). This matches the race report: the fixes are harmless, and `fix_l1_lateral_limit` addresses a high-speed spin that these scenarios rarely reach. Without OT sectors the runs are bit-identical.
- **The stack only overtakes in one setting**, with all OT sectors flagged and the k = 0.5 opponent on f. There it passes once in every run, and its 3-lap mean drops from 35.4 s to 26.9 s.
  - At k = 0.7 and k = 0.9 it never passes, and with the shipped sectors it never passes at all. This also matches the race report: about one lap of observation is needed first, most OVERTAKE attempts abort, and there are 0 completed passes at 70 %.
  - With OT sectors on map_test it crashes into the wall in 4 of 10 k = 0.5 runs.
- **The stack is weak with static obstacles on the narrow map_test**: 1/10 with ABD+KF (4 wall crashes, 3 box hits, 2 timeouts), against 10/10 on f. I did not establish whether the spliner or static avoidance is at fault.
- **Better perception made it worse with static obstacles.** With the oracle, the stack deadlocks:
  - after going around a box it drops back to TRAILING with the box 1.9 m ahead, inside the 2.5 m trailing gap, and commands 0 m/s;
  - no new static-avoidance path starts from there (`trace_episode … 'unicorn:{"detector":"oracle"}' 0 static`);
  - with ABD+KF the box drops out of the tracks at that range, and the car moves on.

  So the stack depends on losing a close static track to escape. This is a behaviour of the shipped state machine and controller that perfect perception exposes. It is not an oracle bug: the oracle range 8 m and front-only gating match the tracker's region. DBSCAN does worse than ABD+KF here for the same reason plus its s-bias (7/10 on f).
- **Compute.** The stack takes 0.4 ms per control tick at p50 and 0.5 ms at p95, including every node. In opponent scenarios, ticks that run the GP opponent-trajectory fit take up to 366 ms, and every f run at k = 0.5 and k = 0.7 misses the 20 ms deadline at least once (10 of 60 at k = 0.9; none in time trial or static). On ROS the GP is its own node and does not block control; in this single-thread wiring it does. Because the bench runs in sim time this does not change the driving, but it is the measured cost. A real-time deployment of this wiring would need the GP on its own thread.

## 4. Kinematic MPC (`mpc`)

**Formulation.** Kinematic LTV MPC from J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design", IEEE IV 2015, in the discretised form of F1TENTH Lab 7 (MIT). Lab 7 follows A. Sakai's PythonRobotics "Model predictive speed and steering control" (MIT). It is reimplemented, not copied.
- State `[x, y, v, ψ]`, input `[a, δ]`, horizon 8 × 0.1 s.
- Linearised about the previous solution, shifted by one step.
- Constraints: `|a| ≤ 5`, `|δ| ≤ s_max`, `|Δδ| ≤ sv_max·dt`, `0 ≤ v ≤ 1.1 × plan max`.
- Q = Qf = diag(13.5, 13.5, 5.5, 13), as in Lab 7. **R = Rd = diag(0.01, 10)**, where Lab 7 uses 100 (§6).
- The sim takes a speed target, so the command is the steering `u_0` and the predicted speed 2 steps ahead.

**Solver.** `clarabel` 0.11.1 from crates.io, **Apache-2.0**, a pure-Rust interior-point conic solver, used as a sparse QP. It must be built with its default features: with `default-features = false`, 0.11.1 fails to compile because it uses `serde_json` unconditionally (an upstream bug). Solve time is 134 µs at p50 and 256 µs at p99. It never failed to solve in the 280 MPC runs.

**Results.**
- Time trial: 18.82 s on f (MAP 18.85, PP 18.77) and 22.75 s on map_test, with steering-rate RMS 1.15 rad/s.
- On the centreline tracks it runs at 1.04–1.05× the profile estimate.
- It has no obstacle term, so like every raceline tracker it fails every static and opponent scenario (0/10), and it causes most of the head-to-head contacts (§5).
- map_test time trial: 9/10, one wall crash.

## 5. Head-to-head

**Protocol** (`--h2h`):
- Both cars start from rest on the raceline, the leader 4 m ahead, at a seeded random position.
- Every unordered pair races once per seed with each car leading (symmetric starts): 10 seeds × 2 orders.
- 3 laps, to a common finish line: the leader's start, crossed for the third time.
- The first car across the line wins. If neither finishes (crash or timeout), the car further along wins.
- **A pass** is a sign change of the along-track gap beyond ±0.5 m.
- **A car–car contact** ends the race. The car behind caused it; within 0.3 m of level it counts as side contact.
- **Solo crashes** are wall or obstacle hits.

Tracks f and map_test (the stack runs only there). 400 races.

**Map f**

| A | B | A wins (from behind) | B wins (from behind) | passes A/B | contacts caused A/B/side |
|---|---|---|---|---|---|
| unicorn | unicorn OT all + rec | 10 (0) | 10 (0) | 0/0 | 0/0/0 |
| unicorn | mpc | 10 (0) | 10 (0) | 0/0 | 0/6/2 |
| unicorn | mppi | 6 (0) | 14 (4) | 0/4 | 0/1/0 |
| unicorn | disparity | 20 (10) | 0 (0) | 10/0 | 0/0/0 |
| mpc | mppi | 11 (1) | 9 (0) | 1/0 | 9/0/0 |
| mpc | disparity | 17 (7) | 3 (0) | 7/0 | 1/3/2 |
| mppi | disparity | 19 (10) | 1 (1) | 10/0 | 0/3/0 |

`unicorn OT all + rec` gave the same rows as `unicorn` against mpc, mppi and disparity. map_test is in `h2h/summary.md`. There disparity crashes on its own in all 20 of its races against the stack, and MPPI crashes on its own 4 times against the stack.

**Both tracks, per driver**

| driver | wins / races | contacts caused | passes made |
|---|---|---|---|
| mppi | 105 / 160 | 4 | 27 |
| unicorn (either config) | 94 / 160 | 0 | 12 |
| mpc | 91 / 160 | 58 | 10 |
| disparity | 16 / 160 | 40 | 0 |

### Reading the head-to-head results
- **The stack never causes a contact**, and it beats the slower disparity extender every time, passing it 10 times on f.
- **The stack never passes a car of similar pace.** Against MPC, and against itself, the leader always wins.
- **MPPI wins most races, but mostly from the front.** Against the stack it wins 4 of 10 from behind on f by passing.
- **MPC wins by leading.** From behind it rear-ends the car ahead: 58 contacts caused. It needs a detector-driven planner to be raced.
- **OT sectors make no difference in head-to-head.** The stack's two configurations give the same rows, because against near-equal pace over 3 laps the GP-gated pass is never planned.

## 6. Tuning protocol

- **Tuning data:** seeds 1000–1004 on `f`, `map_test` and `f1tenth:Spielberg`; time trial and static obstacles.
- **Leaderboard data:** seeds 0–9 on `f`, `map_test`, `Oschersleben` and `Montreal`.
- So the two share no seeds, and Spielberg appears only in tuning.
- Scoring: completion over all runs, then mean lap / estimate (`zoo/score_tuning.py`).

**Correction to stage 1.** Stage 1 tuned MPPI on map f with seeds 0–7. Those seeds overlap the leaderboard, so the stage 1 MPPI numbers were in-sample.

| Round | Candidate | Done | Lap / est |
|---|---|---|---|
| r1 | **mppi `w_lat` 4** | **30/30** | 1.165 |
| r1 | mppi (stage-1 default) | 29/30 | 1.174 |
| r1 | `a_lat_max` 10 | 29/30 | 1.125 |
| r1 | `horizon` 40 | 30/30 | 1.284 |
| r1 | λ 10 | 28/30 | 1.187 |
| r1 | λ 40 | 28/30 | 1.174 |
| r1 | `w_speed` 6 | 27/30 | 1.133 |
| r2 | `w_lat` 4 + `a_lat_max` 10 | 25/30 | 1.111 |
| r2 | `w_lat` 3 + `a_lat_max` 9 | 28/30 | 1.151 |
| r2 | `w_lat` 2 | 28/30 | 1.162 |
| r1 | **mpc R = Rd = diag(0.01, 10)** | **15/15 tt** | 0.973 |
| r1 | mpc Lab 7 default (R = 100) | 10/15 tt | 0.976 (map_test 0/5) |

**MPPI: `w_lat` 4 is the new default.** Every faster variant drops runs on held-out data.
- MPPI is still about 15 % slower than the speed profile.
- On the leaderboard it laps f in 20.17 s against MAP's 18.85 s.

**MPC: R = 10 is the new default.**
- With Lab 7's R = 100 it understeers into the wall on map_test.
- All R = 10 variants are within 1 % of each other.

The obstacle-scenario 0/15 for MPC is structural (it has no obstacle term), not tuning.

## 7. Leaderboard: time trial (10 seeds, 1 lap)

| driver | f | map_test | Oschersleben | Montreal |
|---|---|---|---|---|
| map | 10 · 18.85 | 10 · 22.79 | 10 · 45.06 | 10 · 46.32 |
| pp | 10 · 18.77 | 10 · 22.94 | 10 · 45.25 | 10 · 46.25 |
| stanley | 10 · 19.15 | 0 · wall 10 | 10 · 45.80 | 10 · 46.61 |
| **mpc** | 10 · 18.82 | 9 · 22.75 | 10 · 45.58 | 10 · 46.53 |
| mppi | 10 · 20.17 | 9 · 25.93 | 10 · 57.15 | 10 · 65.80 |
| mppi_st | 10 · 19.85 | 10 · 25.14 | 10 · 55.46 | 10 · 63.72 |
| ftg | 10 · 59.02 | 10 · 58.67 | 10 · 144.03 | 10 · 154.96 |
| disparity | 10 · 27.60 | 0 · wall 10 | 10 · 78.87 | 10 · 105.61 |
| **unicorn** (all configs) | 10 · 20.08 | 10 · 23.79 | n/a | n/a |

**Why the full stack laps slower than bare MAP** (20.08 vs 18.85 s on f): it runs the sector tuner's speed scaling and the state machine's local waypoints, and it starts from rest on the centreline. It is the same controller.

Static and opponent tables for every driver are in `leaderboard/summary.md`. In short:
- **MPPI** remains the only zoo tracker that clears static boxes, because its cost includes the scan.
- **mppi_st** is the most reliable: 10/10 on f, map_test and Oschersleben, 8/10 on Montreal.
- **Montreal with static boxes defeats `mppi`**: 1/10.
- **The k = 0.9 opponent** is easy for `mppi_st`, which completes all 40 runs, and for the stack, which trails it without crashing. All bare trackers crash into it.

Compute at p50 / p99-max per tick: map 5 / 9 µs, mpc 134 / 256 µs, mppi 1.5 / 3.0 ms, mppi_st 2.4 / 3.7 ms, unicorn 0.4 ms (and §3's GP spikes).

## 8. Failures and caveats, plainly

1. **The full stack fails static obstacles on map_test** (1/10).
2. **The full stack never overtakes cars of similar pace**, and it overtakes the k = 0.5 opponent only when every OT sector is flagged (shipped map f has none).
3. **With perfect perception the stack deadlocks** behind static boxes (§3). The shipped state machine and controller rely on losing the track.
4. **The GP fit blocks the stack's control tick** for up to 366 ms in this single-thread wiring.
5. **MPC, MAP, PP and Stanley ignore obstacles.** In head-to-head MPC wins by leading and rear-ends from behind.
6. **MPPI** is about 15 % off the profile pace, and weak on Montreal with boxes.
7. **The DBSCAN baseline is biased in s** by about 0.5 m (near-face centroid). It is a baseline, not a tuned detector.
8. **Recall within 5 m is low for boxes beside the car** (both real detectors).
9. **The recommended fixes have no measurable effect** in these scenarios (one cell, n.s.).
10. **Stage 2 is not directly comparable with stage 1.** Stage 2 uses 2160 beams and 3-lap opponent runs.

## 9. Tests

- **`unicorn-zoo`: 28 unit and 3 closed-loop tests.**
  - New in stage 2: MPC (CSC builder, straight-line acceleration, steering back with the rate limit), DBSCAN clustering and tracking, oracle gating and exactness, ABD+KF yaml parsing, and detector registry overrides.
  - The stadium smoke test now includes `mpc`.
- **`unicorn-zoo-stack`: 2 unit and 2 integration tests.**
  - The fix sets resolve.
  - All OT flags are set.
  - The driver builds with overrides.
  - A missing stack map is a setup error, not a panic.
- **`unicorn-bench`: 5 unit and 6 integration tests.**
  - The full stack completes map f time trial and static obstacles, with a detector precision above 0.9.
  - Oracle metrics are exact.
  - A raceline tracker's rear contact is attributed as `caused`.
  - Head-to-head works from both start orders.
- **Lint and format:** `cargo clippy --all-targets` is clean for all three crates, and `cargo fmt` is applied.

## 10. Gaps for stage 3

- **Learned policies** (ONNX via `tract`/`ort`: TinyLidarNet-style imitation from MAP, PPO) and train vs held-out map generalisation.
- **Robustness sweeps** over μ, scan noise, actuation delay and control rate (25 Hz).
- **An obstacle-aware MPC**, i.e. a detector-fed planner in front of `mpc`, or MPCC with obstacle constraints.
- **The stack on the downloaded tracks.** That needs `speed_scaling.yaml` and `ot_sectors.yaml` generated for them (for example one sector, all OT flags on). It also needs a raceline from `unicorn-globalplan`, not the centreline.
- **The GP fit on its own thread** in the stack driver, so tick times reflect the ROS deployment.
- **The oracle deadlock and the map_test static failures need root-causing** in the state machine and static avoidance. That would be a behaviour change, so the decision is the user's.
- **Flying laps and per-lap metrics** in head-to-head.
