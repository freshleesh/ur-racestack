# Algorithm zoo — stage 1

Stage 1 adds two ROS-free crates:

- **`crates/unicorn-zoo`**: slot traits from `SURVEY.md` §7, nine drivers, a reference-line builder for tracks that have only a centreline, and a synthetic test track.
- **`crates/unicorn-bench`**: the scenario runner, metrics, and the JSONL/CSV/Markdown/HTML report. It ships as a library plus the `unicorn-bench` binary.

**Existing crates are unchanged.** No accessors were added to `unicorn-core`, `unicorn-sim` or `unicorn-control`. Everything the zoo needs was already public. The parity tests still pass: `cargo test -p unicorn-sim -p unicorn-stack -p unicorn-control` ran 36 tests, all ok.

## 1. Interfaces

Everything is in `unicorn_zoo::{obs, slots}`.

- **`Obs<'a>`** is the per-tick input and is borrowed, so building it allocates nothing. Fields:
  - `stamp` (sim time; slots never read the wall clock)
  - `odom`
  - `frenet: Option<FrenetState>` (true pose projected on the reference line)
  - `scan`
  - `refline: &RefLine` (waypoints + `FrenetConverter` + length)
  - `obstacles` (empty in stage 1)
  - `steer` (the steering state reported by the sim)
- **`SlotCtx`** is per-run information: vehicle params, refline, track name, control period `dt`, run `seed`, and the LiDAR offset `laser_x`.
- **Traits:** `Detector`, `Planner`, `Controller` (with `diagnostics()`), and `Policy`. All are `Send`, take `&mut self` and have an explicit `reset`.
- **`Driver`** is either `Stack { detector: Option<_>, planner, controller, plan }` or `EndToEnd(policy)`. `Driver::act` replaces non-finite commands with a stop.

Deviations from the §7 sketch:

| Sketch | Stage 1 | Why |
|---|---|---|
| `plan(&Obs) -> LocalPlan` | `plan(&Obs, &mut LocalPlan)` | No per-tick allocation |
| `detect(&Obs) -> Vec<Obstacle>` | `detect(&Obs, &mut Vec<Obstacle>)` | No per-tick allocation |
| Detector required | `detector: Option<_>` | Stage 1 has no detector entries |
| `Obs.global: &GlobalWaypoints` | `Obs.refline: &RefLine` | Centreline-only tracks have no `GlobalWaypoints` |

The registry is `unicorn_zoo::build_driver(&DriverSpec)`. The CLI accepts `name` or `name:{json}`, for example `mppi:{"samples":1024,"lambda":30}`. Unknown keys are rejected. Every tracker also accepts `plan_horizon` and `plan_speed_scale`, which go to the raceline planner. The resolved parameters are echoed into every record.

## 2. Algorithms

| Name | Slot | What it is | Source / licence basis | Key defaults |
|---|---|---|---|---|
| `map` | Controller | The stack's MAP/L1 controller (`unicorn_control::L1Controller`), fed exactly as `unicorn-stack`'s time trial feeds it (`State::Other`, no opponent, zero accel history); `loop_rate` set to the bench control rate | ForzaETH/UNICORN port, MIT | `stack_master/config/controller.yaml` (embedded copy; `controller_yaml` param to load another) |
| `pp` | Controller | Pure pursuit wrapping `unicorn_control::teaching::PurePursuit`; optional speed-scheduled lookahead `L = max(lookahead, lookahead_time·v)` | Coulter 1992 (CMU-RI-TR-92-01); teaching ref. impl, MIT | `ppc.yaml`: lookahead 1.0 m, wheelbase 0.33, max steer 0.4; `lookahead_time` 0 (= original) |
| `stanley` | Controller | `δ = ψ_e + atan(k·e_fa/(k_soft+v)) + k_yaw(r_traj − r)`, front-axle projection on the plan; servo-delay term omitted | Hoffmann, Tomlin, Montemerlo, Thrun, ACC 2007; reimplemented from the paper | k 1.5, k_soft 1.0, k_yaw 0.05 |
| `mppi` | Controller | MPPI (sample → roll out → exp-weight → update → shift) over `[steer, speed]` targets, rollouts through the sim's own `pid` and steering/accel constraints with a CG kinematic bicycle | Williams et al., ICRA 2016 and ICRA 2017; f1tenth lab8 (MIT) read for structure only, no code taken | K 512, T 30 × 0.04 s, λ 20, σ (0.12 rad, 0.8 m/s), plan horizon 150 pts |
| `mppi_st` | Controller | Same, rollouts through the sim's single-track model (`vehicle_dynamics_st`, 4 Euler sub-steps) | as above | as above |
| `ftg` | Policy | ForzaETH FTG with disparity bubbles (`unicorn_control::Ftg`) — the stack's FTGONLY fallback | ForzaETH/UNICORN port, MIT | `controller.yaml` `ftg_*` (max speed 2.0 m/s) |
| `gap_follow` | Policy | Lab-4 follow-the-gap (closest-point bubble, widest gap, aim at middle) | `creating_autonomous_car` teaching ref. impl | `reactive_controller.yaml` (2.0 m/s) |
| `wall_follow` | Policy | Lab-3 PID right-wall follower | teaching ref. impl | `reactive_controller.yaml` (1.5 m/s, ki 0) |
| `disparity` | Policy | Disparity extender: extend near side of each disparity by half car width + tolerance, aim at the farthest beam in ±90°, no turning into a side wall closer than 0.25 m, speed from free distance ahead | Otterness 2019 blog post (no code licence) — reimplemented from prose | car width 0.30 + 0.10, threshold 0.3 m, 1.5–5.0 m/s |

Trackers get their plan from `RacelinePlanner`. It returns the next N reference points from the nearest one, using a windowed search with a full-search fallback. N is 80, matching the stack's time trial; MPPI uses 150.

### MPPI details

**Cost per step:**
- `w_lat·e²`, `w_heading·ψ_e²` and `w_speed·(v − v_ref)²` against the plan;
- `w_steer_rate·Δδ²`;
- a soft boundary term from the plan's `d_left`/`d_right`;
- a friction proxy `w_lat_acc·(v²·tanδ/L − 8)₊²`;
- an obstacle term from an ego-centred occupancy grid (0.05 m cells) built each tick from the scan and inflated by half the car width plus 0.08 m. Hitting an occupied cell ends the rollout and charges the penalty for every remaining step. If the car already starts inside an inflated cell, it is charged per occupied step instead, so it can escape.

**Determinism.** Noise comes from a ChaCha8 stream seeded with (run seed, tick). Rollouts run in parallel with rayon and are reduced in sample order. Results are bit-identical across thread counts, and a test checks this.

**Tuning (map f, seeds 0–7, time trial + static obstacles).** The defaults came from a short sweep, and three fixes were needed before MPPI was usable:

1. **Steering model overshoot.** The sim's servo is bang-bang at ±3.2 rad/s but runs at 100 Hz. A naive 0.04 s rollout step therefore overshoots by up to 0.128 rad, so the model now moves at most `sv_max·dt` towards the target per step.
2. **Temperature too low.** With λ = 1 the effective sample size was about 1, and white noise accumulated in the nominal sequence (steer-rate RMS 14 rad/s). λ = 20 brings it down to about 3–6.
3. **Control cost on speed.** Williams' control-cost term `γλ·uᵀΣ⁻¹ε` on the speed channel penalises the speed target itself and stalled the car. It now applies to steering only and defaults to γ = 0.

Two further settings came from the sweep:
- Savitzky–Golay smoothing of the update (5-point quadratic) stays on.
- The friction proxy (a_lat_max 8 m/s²) stopped high-speed slides that the kinematic model cannot predict.

## 3. Benchmark

```
nice -n 10 target/<dir>/release/unicorn-bench \
  --drivers map,pp,stanley,mppi,mppi_st,ftg,gap_follow,wall_follow,disparity \
  --scenarios tt,static,opp0.5,opp0.7 \
  --tracks f,map_test,f1tenth:Oschersleben,f1tenth:Montreal \
  --seeds 10 --threads 4 --rollout-threads 4 --out results/zoo/stage1
```

**Protocol (Evans et al., arXiv 2402.18558).** Each seed starts from rest at a uniformly random point on the centreline, heading along it. An episode ends at the first of:
- one completed lap (`--laps`), measured as progress along the reference line from the start;
- a collision;
- a timeout of `max(3 × laps × est_lap_time, laps × length / 1 m/s)`.

**Configuration:**
- sim dt 0.01 s (RK4), with 2 steering-delay steps as in the sim;
- 1080 beams over 4.7 rad, scan noise σ 0.01;
- control rate 50 Hz with zero-order hold. This is the stack's real controller rate. SURVEY §7 suggested 25 Hz, which is available via `--ctrl-hz`.

**Scenarios:**
- **`time_trial`**: the ego car alone.
- **`static_obs3`**: three 0.5 × 0.3 m boxes drawn into the occupancy map on the reference line, aligned with it, at least 8 m ahead of the start and 8 m apart. A box is placed only where the wider side leaves at least 0.7 m.
- **`opp_k{0.5,0.7}`**: a second car 8 m ahead of the ego on the raceline. It is driven by `pp` (lookahead `max(1.0, 0.3·v)`) at k × raceline speed. Both cars see each other in their scans.

**Collision classes:**
- `car`: the sim's `collision_idx` is set;
- `obstacle`: the crash is within 0.9 m of a box;
- `wall`: everything else.

**Metrics per record:**
- laps completed and lap times;
- crash kind, time and progress fraction; timeout flag;
- signed progress in metres (negative means the car drove the wrong way);
- average speed;
- lateral error RMS and max against the reference line. The car starts on the centreline, so the max includes the initial centreline-to-raceline offset;
- steering-rate RMS of the commands;
- saturation fraction (`|δ_cmd| ≥ 0.95·s_max`);
- per-tick `Driver::act` wall time p50/p95/p99/max and misses of the 20 ms deadline;
- the opponent's crash flag;
- the full sim config and vehicle params, the resolved driver params, and the scenario params.

`git_sha` is null because the workspace is not a git repository. It is taken from `UNICORN_GIT_SHA` when set.

**Outputs** go to `results/zoo/stage1/`:
- `records.jsonl` (1440 rows);
- `summary.csv` and `summary.md`, one row per driver × scenario × track;
- `leaderboard.html`, self-contained with no external resources and sortable columns;
- `meta.json` and `run.log`.

The full run took 451 s of wall time: 4 episode threads plus 4 rayon rollout threads, 8 in total.

Episodes run on plain `std::thread`s, not a rayon pool. A first run used a rayon pool, and a rayon worker waiting on MPPI's rollouts steals other episodes in the meantime. That inflated single ticks to 2–109 s. Episode outcomes do not depend on this, because they are deterministic in sim time and were identical across runs; only the timing did.

**Tracks:**
- **Stack maps:** `f` and `map_test`, the only maps in `stack_master/maps` with a `global_waypoints.json`. Their reference line is the IQP raceline. The tree is read only.
- **f1tenth_racetracks** (GPL-3.0): `zoo/fetch_tracks.sh` downloads the tarball at runtime into the untracked `zoo/cache/f1tenth_racetracks/` and writes a README there with the licence. Only `*.png`, `*.yaml` and `*.csv` are extracted, and only regular files are copied. `zoo/.gitignore` ignores the cache. Loading is defensive:
  - track names must match `[A-Za-z0-9_-]`;
  - the image path comes from the yaml file name, so the yaml's `image:` field is ignored;
  - files are capped at 64 MB, and the CSV at 200k finite rows.

### Limitation: centreline tracks

The downloaded tracks have no optimised raceline. Their reference line is the centreline with a point-mass, curvature-limited speed profile:
- `v ≤ sqrt(a_lat/|κ|)`, κ from headings smoothed over 9 points;
- forward and backward passes with `a_acc`/`a_dec`.

The default is v_max 8, a_lat 4.5, a_acc 4.5, a_dec 5.0, chosen to match the map-f IQP raceline's envelope (max v²κ 4.5, ax +4.9/−5.3, top speed 8.7). It ignores the power curve and combined slip.

So on those tracks, "lap time" means how well a driver follows this profile, not racing pace, and it cannot be compared with raceline tracks. "Lateral error" there is measured against the centreline. The CSV also ships a `*_raceline.csv`, but stage 1 does not use it.

## 4. First leaderboard

> **Rerun on the current build (stage 3, 2026-11-08).** Every number in this section comes from a rerun of the stage-1 experiment with the stage-3 build, in which `serde_json`'s `float_roundtrip` feature is set workspace-wide (`docs/PORTING.md`, last section). The original stage-1 run was built without it, so `global_waypoints.json` floats were parsed up to 1 ulp differently. Its results are kept in `results/zoo/stage1_old_build/`; this rerun is in `results/zoo/stage1/`.
>
> **Settings are stage 1's, not the current defaults:** 1080 beams, 1-lap opponent runs, MPPI with its stage-1 `w_lat` of 8 (labelled `mppi:{"w_lat":8.0}` in the records; the stage-2 default is 4).
>
> **What changed:** 128 of 144 (driver, scenario, track) groups are bit-identical to the old build. The 16 that differ are all `mppi` and `mppi_st` on the two raceline tracks (f, map_test), the only drivers sensitive to 1-ulp input changes (sampling-based and chaotic). Most moved within noise. A few moved by more than noise at n = 10, for example `mppi` at k = 0.7 on map_test went from 7/10 to 2/10 completed, and `mppi_st` at k = 0.7 on f from 4/10 to 6/10. Read MPPI's opponent cells as having that much run-to-run spread.

Each cell is: completed/10 · mean ± std lap time [s] over completed laps · crashes wall/car/obstacle · `tN` = N timeouts.

Estimated lap times for the reference lines:
- f (raceline): 20.37 s
- map_test (raceline): 23.89 s
- Oschersleben (centreline profile): 43.54 s
- Montreal (centreline profile): 44.72 s

#### Time trial

| driver | f | map_test | Oschersleben | Montreal |
|---|---|---|---|---|
| map | 10/10 · 18.85±0.27 · w0/c0/o0 | 10/10 · 22.79±0.04 · w0/c0/o0 | 10/10 · 45.06±0.07 · w0/c0/o0 | 10/10 · 46.32±0.10 · w0/c0/o0 |
| pp | 10/10 · 18.77±0.09 · w0/c0/o0 | 10/10 · 22.94±0.03 · w0/c0/o0 | 10/10 · 45.25±0.06 · w0/c0/o0 | 10/10 · 46.25±0.09 · w0/c0/o0 |
| stanley | 10/10 · 19.15±0.07 · w0/c0/o0 | 0/10 · — · w10/c0/o0 | 10/10 · 45.80±0.07 · w0/c0/o0 | 10/10 · 46.61±0.11 · w0/c0/o0 |
| mppi | 10/10 · 20.34±0.24 · w0/c0/o0 | 10/10 · 25.71±0.25 · w0/c0/o0 | 10/10 · 57.21±0.44 · w0/c0/o0 | 9/10 · 66.00±0.98 · w1/c0/o0 |
| mppi_st | 10/10 · 20.02±0.13 · w0/c0/o0 | 10/10 · 25.11±0.60 · w0/c0/o0 | 10/10 · 55.56±1.25 · w0/c0/o0 | 10/10 · 62.82±0.78 · w0/c0/o0 |
| ftg | 10/10 · 62.24±0.38 · w0/c0/o0 | 10/10 · 63.33±0.12 · w0/c0/o0 | 10/10 · 151.99±0.35 · w0/c0/o0 | 10/10 · 159.27±0.20 · w0/c0/o0 |
| gap_follow | 1/10 · 44.98±0.00 · w0/c0/o0 t9 | 10/10 · 47.12±0.09 · w0/c0/o0 | 10/10 · 131.38±0.02 · w0/c0/o0 | 10/10 · 145.60±0.12 · w0/c0/o0 |
| wall_follow | 10/10 · 61.27±0.23 · w0/c0/o0 | 10/10 · 59.78±0.05 · w0/c0/o0 | 10/10 · 172.44±0.03 · w0/c0/o0 | 10/10 · 189.73±0.05 · w0/c0/o0 |
| disparity | 10/10 · 27.68±0.53 · w0/c0/o0 | 0/10 · — · w10/c0/o0 | 10/10 · 79.39±0.73 · w0/c0/o0 | 9/10 · 106.24±0.24 · w1/c0/o0 |

#### Static obstacles (3 on the reference line)

| driver | f | map_test | Oschersleben | Montreal |
|---|---|---|---|---|
| map | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 |
| pp | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 |
| stanley | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 |
| mppi | 10/10 · 20.68±0.24 | 9/10 · 27.22±1.87 · w1 | 9/10 · 57.54±0.63 · w1 | 2/10 · 66.61±0.10 · w2/o6 |
| mppi_st | 10/10 · 20.30±0.23 | 10/10 · 25.72±0.65 | 10/10 · 56.02±0.93 | 6/10 · 64.94±0.38 · w1/o3 |
| ftg | 9/10 · 63.18±0.59 · o1 | 2/10 · 63.56±0.03 · o8 | 10/10 · 152.35±0.40 | 6/10 · 161.52±0.42 · o4 |
| gap_follow | 0/10 · w3/t7 | 0/10 · w1/o9 | 0/10 · w2/o8 | 0/10 · o10 |
| wall_follow | 1/10 · 61.28±0.00 · o9 | 0/10 · o10 | 0/10 · o10 | 0/10 · o10 |
| disparity | 10/10 · 28.66±0.64 | 1/10 · 39.90±0.00 · w9 | 10/10 · 80.46±0.95 | 9/10 · 106.74±1.06 · w1 |

#### Slow opponent, k = 0.5

| driver | f | map_test | Oschersleben | Montreal |
|---|---|---|---|---|
| map | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 |
| pp | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 |
| stanley | 3/10 · 19.18±0.07 · c7 | 0/10 · c10 | 0/10 · c10 | 2/10 · 46.65±0.04 · c8 |
| mppi | 10/10 · 20.77±0.61 | 5/10 · 26.87±1.54 · w1/c4 | 6/10 · 58.02±0.40 · c4 | 4/10 · 68.50±2.32 · w2/c4 |
| mppi_st | 9/10 · 20.13±0.38 · c1 | 6/10 · 27.14±1.89 · w1/c3 | 8/10 · 56.34±0.82 · c2 | 9/10 · 64.57±1.83 · c1 |
| ftg | 10/10 · 62.24±0.38 | 10/10 · 63.33±0.12 | 10/10 · 151.99±0.35 | 10/10 · 159.27±0.20 |
| gap_follow | 1/10 · 44.98±0.00 · w2/t7 | 10/10 · 47.12±0.09 | 10/10 · 131.38±0.02 | 10/10 · 145.60±0.12 |
| wall_follow | 10/10 · 61.27±0.23 | 10/10 · 59.78±0.05 | 9/10 · 172.43±0.03 · c1 | 0/10 · c10 |
| disparity | 5/10 · 29.82±1.85 · c5 | 4/10 · 41.17±0.66 · w6 | 10/10 · 86.89±0.62 | 9/10 · 105.82±0.84 · w1 |

#### Slow opponent, k = 0.7

| driver | f | map_test | Oschersleben | Montreal |
|---|---|---|---|---|
| map | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 |
| pp | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 | 0/10 · c10 |
| stanley | 0/10 · c10 | 0/10 · w3/c7 | 1/10 · 45.66±0.00 · c9 | 0/10 · c10 |
| mppi | 8/10 · 20.70±0.49 · c2 | 2/10 · 29.09±0.67 · w2/c6 | 2/10 · 58.42±0.85 · c8 | 10/10 · 66.78±0.79 |
| mppi_st | 6/10 · 20.33±0.41 · c4 | 2/10 · 27.47±1.68 · c8 | 6/10 · 57.70±2.74 · c4 | 10/10 · 65.49±0.61 |
| ftg | 10/10 · 62.28±0.43 | 5/10 · 63.41±0.43 · w3/c2 | 10/10 · 152.16±0.42 | 0/10 · c10 |
| gap_follow | 1/10 · 44.98±0.00 · c5/t4 | 10/10 · 47.12±0.09 | 0/10 · c10 | 0/10 · c10 |
| wall_follow | 7/10 · 61.31±0.26 · c3 | 9/10 · 59.77±0.04 · c1 | 3/10 · 172.45±0.05 · c7 | 0/10 · c10 |
| disparity | 10/10 · 27.51±0.37 | 0/10 · w10 | 10/10 · 79.16±0.81 | 9/10 · 106.11±0.41 · w1 |

#### Time trial: tracking, comfort and compute (mean over the 4 tracks)

| driver | lat RMS [m] | lat max [m] | steer-rate RMS [rad/s] | saturation | p50 [µs] | p95 [µs] | p99 max [µs] |
|---|---|---|---|---|---|---|---|
| map | 0.073 | 0.303 | 0.96 | 0.010 | 5 | 6 | 12 |
| pp | 0.070 | 0.319 | 0.50 | 0.003 | 1 | 1 | 2 |
| stanley | 0.156 | 0.404 | 1.17 | 0.008 | 1 | 1 | 1 |
| mppi | 0.202 | 0.590 | 5.85 | 0.023 | 1434 | 1672 | 2777 |
| mppi_st | 0.193 | 0.532 | 5.67 | 0.027 | 2343 | 2889 | 3684 |
| ftg | 0.605 | 1.269 | 1.05 | 0.006 | 1 | 1 | 2 |
| gap_follow | 0.318 | 1.034 | 6.39 | 0.147 | 2 | 2 | 3 |
| wall_follow | 0.397 | 0.983 | 8.15 | 0.023 | 0 | 0 | 0 |
| disparity | 0.603 | 0.976 | 2.95 | 0.169 | 3 | 3 | 5 |

The compute numbers are wall time on a shared machine. MPPI's rollouts share a 4-thread pool with the other 3 concurrent episodes, so read the numbers as orders of magnitude. Across all 1440 runs no tick missed the 20 ms deadline, and the slowest single tick was 8.3 ms.

## 5. Reading the results honestly

- **Raceline-only trackers cannot handle obstacles or opponents.** `map`, `pp` and `stanley` failed every static-obstacle run, and `map`/`pp` crashed into the opponent on all 80 opponent runs (`stanley` completed 6). Stage 1 has no detector and no avoidance planner, so this is expected. In the real stack, MAP gets its plan from the state machine and the spliner/overtake planners. The bench result for `map` is **not** a result for the UNICORN stack.
- **`map` vs `pp` in time trial.** Fixed-lookahead pure pursuit matches or beats MAP on lap time (18.77 vs 18.85 s on f). MAP is not better in pure time trial on these maps, so the comparison does not favour it. MAP runs 18.5–19.3 s from a standing start at a random point. The stack's own fixed-start time trial reports 18.3 s.
- **Stanley** crashes on every `map_test` run. That track is narrow, and Stanley cuts corners at the front axle. The defaults (k 1.5) were not tuned per track.
- **MPPI** is the only tracker that clears static obstacles, because its cost includes the scan occupancy grid. It also overtakes the slow opponent on f.
  - **Slower than the profile on downloaded tracks** (57 vs 45 s). It was tuned only on map f. The friction proxy and the speed weight are conservative on long, fast centrelines.
  - **Weak on Montreal with static obstacles** (2/10 for `mppi`, 6/10 for `mppi_st`).
  - **Choppier steering than MAP or PP**: steering-rate RMS is about 6 rad/s against about 1.
  - **Not a racing planner.** In opponent runs it often trails and then touches the car ahead (k = 0.7 on Oschersleben: 8 car crashes).
  - **About 1.5 ms per tick at p50 (2.4 ms for `mppi_st`)**, which fits a 50 Hz budget.
  - **Needs per-track tuning.** A small tuning harness is the obvious next step.
- **`mppi_st` vs `mppi`:** the single-track rollouts are a little faster and more reliable in time trial and static obstacles, at about 1.8× the compute.
- **Reactive defaults are slow on purpose.** `ftg`, `gap_follow` and `wall_follow` use the stack's fallback speeds of 1.5–2 m/s. Their lap times only show completion, not pace.
- **`gap_follow` turns around on map f** in 9 of 10 seeds. Signed progress goes negative, and the runs time out. It aims at the middle of the widest gap measured in beams, and on f's wide sections that can point backwards.
- **`disparity`** completes most raceline and centreline runs and handles obstacles well. It fails on `map_test` (0/10 time trial, all wall crashes), where the corridor is narrower than its tolerance assumes. Its parameters are a first guess, not tuned.
- **Odd opponent results** come from emergent interactions with a PP opponent that varies its speed, and they are not tuned away. Examples: `ftg` 10/10 at k = 0.5 but 0/10 at k = 0.7 on Montreal; `wall_follow` 0/10 on Montreal at both k.

## 6. Tests

- **`unicorn-zoo`: 21 unit tests and 3 closed-loop tests.**
  - Every registered driver laps the synthetic 49 m stadium without crashing.
  - The trackers stay within 0.7 m of the line.
  - MPPI is bit-identical between runs and between parallel and serial evaluation.
  - Unit tests cover Stanley's control law, MPPI's model, grid, rollout costs, escape ranking and SG smoothing, the disparity extension and side check, the track builder (curvature, profile, rejection of bad input), and the registry (overrides, unknown keys).
- **`unicorn-bench`: 5 unit tests and 4 integration tests.**
  - All scenarios run on the stadium, and all report writers work (the HTML has no external URLs).
  - Episodes are deterministic.
  - Boxes render into the map.
  - A map-f time trial with `map` lands between 17.5 and 21 s. This test skips when the stack checkout is missing.
- `cargo clippy --all-targets` is clean for both crates; the warnings that remain are in `unicorn-core`/`unicorn-sim`, which were left untouched. `cargo fmt` was applied to both crates.

## 7. Gaps for stage 2

- **Linear MPC** (kinematic LTV, Lab-7 formulation) on OSQP or Clarabel, and MPCC. Neither is in stage 1.
- **Detector slot.**
  - Wrap the existing ABD + KF tracker (`unicorn-perception`) and add a DBSCAN baseline.
  - Add an oracle mode that fills `Obs.obstacles` from sim ground truth. With it, `map` can run in its real TRAILING/OVERTAKE states using the stack's state machine and spliner, instead of being judged as a bare raceline tracker.
  - Add precision/recall and (s, d) RMSE metrics.
- **Learned policies.** TinyLidarNet-style 1D-CNN (imitation from MAP) and a PPO MLP through ONNX/`tract`, plus train-map vs held-out-map generalisation.
- **Multi-agent head-to-head.** Two zoo drivers against each other, with overtake success rate, time to overtake, collisions caused vs suffered, and final position. `opp_k0.9` is also missing.
- **Robustness sweeps.** Friction μ, scan noise, actuation delay, and control rate (25 Hz per SURVEY).
- **Missing metrics.** Flying laps (`--laps 2+` and dropping the first), heading and velocity tracking error, longitudinal jerk, max slip angle, and off-track time. Lateral error should be reported separately after the car converges, because the current max includes the start offset.
- **Reference lines for downloaded tracks.** Use `*_raceline.csv` or run `unicorn-globalplan` on the downloaded maps, so their lap times become comparable.
- **Tuning harness.** Per-track tuning for `mppi`, `stanley` and `disparity`, with tuning seeds kept apart from the leaderboard seeds.
