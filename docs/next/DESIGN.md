# unicorn-next: design

`crates/unicorn-next` is a new driver for the zoo bench, built for simulation only. It replaces the stack's "state machine + hand-made splines + separate tracking controller + per-sector tuning" with four parts:

1. **An offline raceline with a physics speed profile.**
2. **One online planner.** Following, overtaking and avoiding a box are candidates compared by one physical number, not discrete states.
3. **A planner-agnostic predictive safety filter.**
4. **Simple opponent prediction.**

It has **two tuning knobs**. Results are in `docs/next/RESULTS.md`.

```
 scan ─► detector (abd_kf, the stack's) ─► moving objects ─┐
 scan ─► non-wall scan points (static obstacles) ──────────┤ world model (world.rs)
                                                           ▼
 prior map + bench reference line ─► raceline (line.rs) ─► lattice planner (lattice.rs)
                                                           │  plan: lateral path + time rollout
                                                           ▼
                                      pure pursuit + speed command (policy.rs)
                                                           │  (steer, speed)
                                                           ▼
                                      safety filter (filter.rs) ─► sim
```

Registry names: `next` (everything above) and `safe:{"inner":"<any driver spec>"}`, which puts any zoo driver behind the same filter. Both are reachable from `unicorn-bench --driver`.

## 1. Physical parameters vs. tuning knobs (`physics.rs`)

### 1.1 Physical (measured, not tuned)

| Quantity | Source | Value (sim) |
|---|---|---|
| `μ`, `C_Sf`, `C_Sr`, `lf`, `lr`, `h`, `m`, `I` | vehicle description (`SlotCtx::vehicle`, the stack's `SIM/dynamics.yaml`) | 1.0489, 4.718, 5.4562, 0.159, 0.171, 0.074, 3.47, 0.047 |
| `s_max`, `sv_max`, `a_max`, `v_switch`, `v_max`, width, length | same | 0.419 rad, 3.2 rad/s, 9.51 m/s², 7.32 m/s, 20 m/s, 0.203 m, 0.58 m |
| control period `dt` | bench | 0.02 s |
| steering delay | platform: the sim's 2-step buffer at 10 ms, i.e. one control period | 0.02 s |
| speed-loop gains `kp` | platform: f110_gym PID, `10·a_max/v_max` (accelerating) and `10·a_max/|v_min|` (braking) | 4.76, 19.0 1/s |
| scanner offset | `SlotCtx::laser_x` | 0.27 m |
| scanner range noise | sensor spec (sim default) | 0.01 m |
| `g` | | 9.81 m/s² |

The driver is never told the true μ. In the μ sweep it keeps the nominal 1.0489.

### 1.2 The tuning knobs: 2

| Knob | Meaning | Value | Chosen on |
|---|---|---|---|
| `aggressiveness` α | Fraction of the physical limits the plan uses: the friction circle `α·μ·g`, and a fraction α of the critical speed² under braking (§2.3) | 0.6 | tuning seeds 1000–1004 on f, map_test, Spielberg (RESULTS §1) |
| `margin` m | Clearance from walls, boxes and cars beyond the car's own footprint [m] | 0.2 | same |

The planning horizon is **not** a knob. It is derived (§1.3).

### 1.3 Derived quantities (`Derived`, `Physical` methods)

| Quantity | Derivation |
|---|---|
| combined acceleration budget | `a_tot = α μ g` |
| plan braking | `a_brake = min(a_tot, a_max)`, then the yaw-stability limit at speed (§2.3) |
| horizon | `T = v_top / a_brake + steering delay`: the time to brake to rest from the raceline's top speed. 1.3–2.1 s on the tracks here |
| collision body | `front = max(L/2, laser_x + wheelbase/2)`, `rear = L/2`. The sim's wall collision is a TTC test on a box of half length `wheelbase/2` around the scanner, so the body reaches 0.435 m ahead of the reference point, not 0.29 m. Seven discs of radius ≈ half width cover it |
| raceline wall clearance | every footprint disc ≥ `radius + m` from the nearest wall, at the line heading |
| line sampling step | wheelbase / 2 |
| curvature smoothing window | one wheelbase |
| understeer gradient | `K(a) = [lr/(C_Sf (g lr − a h)) − lf/(C_Sr (g lf + a h))]/μ`: linear tyres with load transfer `a·h` (§2.3) |
| steering for curvature κ at speed v | `atan(L κ) + K(0) v² κ`, with κ clipped to `μ g / v²` |
| pure-pursuit look-ahead | `v · (s_max/sv_max + steering delay)`, at least two wheelbases |
| tyre lag (used by the filter's backup tracker) | `v L / (μ g (C_Sf lr + C_Sr lf))` |
| shortest lateral transition for a move Δd with initial slope d′₀ at speed v | solve `v²(5.77·|Δd|/L² + 4·|d′₀|/L) ≤ a_tot` for L (peak d″ of the quintic and of the slope term); at least two wheelbases |
| layer spacing for transition end points | one car length |
| replanning hysteresis | a new plan replaces the kept one only if it arrives more than one control period earlier |
| RSS gap | ego braking at its stable limit must stop behind where the object stops braking at its own limit |
| filter clearance tolerance | 2 × scanner range noise + half a map cell |
| filter candidate steps | lateral steps of ¼ μg (as curvature through the steering law), longitudinal steps of ¼ a_max (through the speed-loop gain) |

### 1.4 Fixed algorithmic constants (not tuned, listed for honesty)

These are resolutions, not behaviour knobs. None was varied during development to improve results, except where noted.

- Lattice:
  - lateral target step: half the car width;
  - transition-length factors {1, 2} × the shortest transition;
  - hold lengths {0, ¼, ½} of the path length;
  - 40 rollout steps per horizon, rolled out to at most 3 horizons;
  - the look-ahead over which target offsets are collected: one horizon at the current speed.
- Filter:
  - at most 60 rollouts;
  - backups: path keeping and steering hold;
  - integration step 10 ms.
- Sampling prototype (`sampling.rs`): K = 256, N = 20, σ_δ = one step of slew, σ_a = a_brake/2, λ = mean feasible cost spread.
- Detector: the stack's `abd_kf` with its shipped `opponent_tracker_params.yaml` (33 perception parameters). They are reused unchanged and counted separately in §6.

## 2. Offline raceline (`line.rs`)

### 2.1 Geometry: minimum curvature in the measured corridor

**Method.** The discrete minimum-curvature QP of Braghin, Cheli, Melzi, Sabbioni, "Race driving simulation: minimum curvature" (VSD 2008). The same QP underlies Heilmeier et al., "Minimum curvature trajectory planning and control for an autonomous race car" (VSD 2020).
- Points `r_i = c_i + α_i n_i` on the normals of a uniformly sampled reference.
- Minimise `Σ|r_{i−1} − 2 r_i + r_{i+1}|²` subject to `lo_i ≤ α_i ≤ hi_i`.
- Solved with Clarabel (Apache-2.0, already a workspace dependency, same version and features).
- Re-linearised three times.

**Corridor.** It comes from the **prior map**, not the csv widths: walk each normal while every footprint disc keeps `radius + m` from the walls. The walk is capped by the reference's own widths, so it cannot leak through gaps into a neighbouring section.

**One pipeline for every track.** The bench's reference line is the input: the stack's IQP raceline on f and map_test, the centreline on the downloaded tracks. It is always re-optimised. There is no per-track input.

### 2.2 Speed: friction circle and motor

Forward–backward passes:
- `v² |κ| ≤ a_tot`;
- accelerating: `min(a_drive(v), √(a_tot² − (v²κ)²))`, where `a_drive` is the model's constant-power limit above `v_switch`;
- braking: `√(a_brake² − (v²κ)²)`, then the stability limit (§2.3).

**No sector scaling.** α scales everything uniformly.

### 2.3 Yaw stability under braking: the main physical finding

During development every driver variant spun or ran wide above about 8 m/s when it braked into corners. The cause is in the vehicle model, so the derivation is written out here.

**Linear tyres with load transfer.** Front and rear cornering stiffness are `μ C_S F_z`, with `F_zf ∝ g lr − a h` and `F_zr ∝ g lf + a h`. The steady-state understeer gradient is

`K(a) = [ lr / (C_Sf (g lr − a h)) − lf / (C_Sr (g lf + a h)) ] / μ`.

With the sim's parameters:
- `K(0) = +0.0028 rad/(m/s²)`: mild understeer;
- K crosses zero at a braking deceleration of about **1.6 m/s²**;
- under harder braking the car oversteers, and the single-track model is unstable above `v_crit = √(−L/K(a))`:

| braking | 3 m/s² | 5 m/s² | 9.5 m/s² |
|---|---|---|---|
| `v_crit` | 11.3 m/s | 7.1 m/s | 4.3 m/s |

This is why full braking at speed spins the car in this simulator. It is also a plausible mechanism for crashes of other drivers on the 15 m/s generated racelines (STAGE3 §5). I did not test that.

**Rule.** `next` brakes at most at the deceleration that keeps `v² ≤ α · v_crit(a)²` (`Physical::brake_limit`). The aggressiveness knob is reused for this, so no new knob is added. The rule applies in:
- the speed profile;
- the lattice rollouts and the RSS gap;
- the speed command;
- the safety filter's backup braking (with α = 1, combined with the friction circle).

### 2.4 Understeer feed-forward and the friction clamp

The tracker's steering for a curvature κ is `atan(L κ) + K(0) v² κ`. At 7 m/s² lateral acceleration the understeer term is about 0.02 rad, comparable to `L κ`.

The curvature is clipped to `μ g / v²` first. No command may ask for more lateral acceleration than the tyres give. This is the direct fix for the crash chain in `docs/IMPROVEMENTS_ko.md`: L1 0.7 m demanded 36 m/s² against about 10 available.

When the clip binds, the speed command is reduced to `√(a_tot/κ)`, at no more than the stable braking rate.

## 3. Online planner (`lattice.rs`)

**Candidates.** Frenet lateral profiles (M. Werling, J. Ziegler, S. Kammel, S. Thrun, "Optimal trajectory generation for dynamic street scenarios in a Frenét frame", ICRA 2010): a quintic from the measured `(d, d′)` to a target offset `d_T`, a hold, and a quintic back to the raceline. The shape is close to T. Stahl et al., "Multilayer graph-based trajectory planning for race vehicles in dynamic scenarios" (ITSC 2019).
- Targets span the corridor ahead in steps of half the car width.
- Transition end points sit on fixed along-track layers, one car length apart, so successive plans share their end points.
- The previous plan is kept as a candidate (`KEEP`) without re-anchoring its stored profile (§7, item 3).

**Feasibility (hard).**
- **Corridor:** the reference point plus the heading-dependent footprint extension must stay inside it. A car that starts outside must re-enter within the shortest transition.
- **Static scan points:** a path that meets one must have stopped before it. The backward pass sets the speed to 0 there.
- **Moving objects:** predicted at constant Frenet velocity. Footprints plus margin must never overlap at equal times.
- **RSS speed limit** for objects in the lane ahead (Shalev-Shwartz, Shammah, Shashua, arXiv 1708.06374): the ego, braking at its stable limit, must stop behind where the object stops if it brakes at its own limit.

**Speed along a candidate.** A time rollout under:
- the friction circle on the candidate's own curvature;
- the motor limit;
- the stable braking limit;
- braking feasibility to the raceline's speed at the path end;
- the RSS limit.

**Objective: positions, then time to a common end point ("time to position").** Every candidate ends on the raceline at the same `s_end` (one horizon at the raceline's top speed). The planner ranks feasible candidates lexicographically:
1. most moving objects that are ahead now and behind the ego when it reaches `s_end`;
2. earliest arrival.

Two racing behaviours follow from this ranking and the hard constraints:
- **Following closely, then attacking.** Close following comes from the RSS speed limit: the car follows as close as the stopping physics allows, with no gap knob. The attack is chosen on the first tick a pass candidate becomes feasible.
- **Late braking.** Braking points are decided online by each candidate's own backward pass on its own curvature with the full friction budget, not by the raceline's offline speed profile. A tighter inside line that brakes later is reachable whenever it gains the position.
- **Overtaking is not a state.** A pass is chosen when going around arrives earlier than following, and dropped as soon as it no longer does.
- **Two things failed during development (§7):**
  - an earlier objective, progress at a fixed time, was myopic: it preferred holding an inside offset;
  - a measured-state start combined with a curvature-feed-forward tracker never converged (a Zeno effect).
- **No weights.** The only comparison is arrival time, plus a hysteresis of one control period.

**Infeasible case.** If every candidate is infeasible, the planner ranks them by the latest object overlap, then the smallest corridor violation, then time. The safety filter is the last line.

**Tracker.** Pure pursuit (R. C. Coulter, "Implementation of the pure pursuit path tracking algorithm", CMU-RI-TR-92-01, 1992) on the plan.
- Look-ahead `v·(s_max/sv_max + delay)`, at least two wheelbases.
- The pose is propagated by the steering delay.
- Steering goes through the understeer and friction law (§2.4).

**Speed command.** The rollout's first-step acceleration, converted through the platform's speed-loop gain: `v_cmd = v + a/kp`.

## 4. Opponent prediction (`predict.rs`, `world.rs`)

- **Moving objects:** detector tracks predicted to **follow the track's published reference line** (the bench reference: the stack's raceline on stack maps, the centreline on downloaded tracks) at their observed lateral offset and along-track speed.
  - The prediction is sampled every 0.25 m of travel and expressed in the planner's own frame.
  - The first version assumed constant d on the planner's own line. That is wrong wherever the opponent's line and ours diverge, and it caused most side contacts in the near-equal-pace scenarios.
  - This is the "follows the raceline at its observed speed" model, and the filter uses the same paths with worst-case braking along them.
- **Static obstacles:** raw scan points that are not walls of the prior map (more than 2 cells plus 2σ range noise away), bucketed along s.
  - Points are used rather than the detector's box: it reported a 0.5 m box as 0.3 m.
  - Points within a car length of a moving track are excluded, since that object is predicted instead.

## 5. Safety filter (`filter.rs`), planner-agnostic

**Concept.** K. P. Wabersich, M. N. Zeilinger, "A predictive safety filter for learning-based control of constrained nonlinear dynamical systems" (Automatica 2021). Safety is certified with an explicit backup controller, as in Gurriet, Mote, Ames, Feron, "An online approach to active set invariance" (CDC 2018).

**Each tick:**
1. Roll the car's own single-track model forward from the measured state. It uses the nominal parameters, the 1-period steering delay, the speed-loop PID, and RK4 at 10 ms. The proposed command is held for one control period. Then a backup takes over:
   - (a) braking inside the friction circle and the stability limit, while path-keeping on the reference line at the current offset (pole-placement law: ζ = 1, ω = 1/τ_lag);
   - (b) the same braking with the steering held.
2. The command is safe if, for either backup, all seven footprint discs keep clear of:
   - the prior map's walls;
   - non-wall scan points;
   - every moving object, assumed to brake as hard as it stably can (RSS worst case for a car ahead).
3. If unsafe, candidates are tried until one is safe. Every braking level comes before any lateral change: ¼ a_max longitudinal steps, then ¼ μg lateral steps.
   - Braking first also lowers the impact energy if the prediction is wrong.
   - In development, a swerve certified on the visible face of a box stopped being safe once the box's hidden side came into view.
4. **Recursive feasibility.** The continuation of the backup that certified the previous command is always a candidate.
5. **No safe command:** full braking with path keeping.

Three further rules:
- **Occlusion shadow:** every non-wall scan point is extended one car length along its ray (assumed occupied).
- **Start inside the tolerance:** a rollout that starts inside the tolerance counts as colliding only if it reduces the clearance.
- **Deadlock escape:** stopped, with every forward command blocked for over 1 s, a slow reverse (−0.5 m/s, mirrored steering) may be certified. Without it the car stayed stopped nose-in at a wall for 80 s after an off-line moment.

**Interface.** The filter has no knobs and its own detector (`abd_kf`). `safe:{"inner": ...}` wraps any driver, including the full stack.

**Telemetry.** The filter's state goes into the replay:
- the state string `…|SF <amount>`;
- the backup trajectory in `StackState.recovery`;
- `filter` events when an override starts.

## 6. Parameter count: stack → next

From the census of the stack's pipeline (`docs/next/STACK_PARAMS.md`; race.launch, sim, lane_change; parameters declared and read):

| | stack | next |
|---|---|---|
| state machine + planner gating | 62 | 0 |
| static avoidance / start / recovery / lane change (SQP 8 more) | 29 (+8) | 0 |
| controller (L1 + FTG) | 40 | 0 |
| opponent prediction (GP) | 6 | 0 |
| sector tuners (global keys) | 4 | 0 |
| raceline generation (global planner + optimiser ini) | 13 | 0 (the margin knob) |
| per-sector entries, map f | 18 | 0 |
| **tuning knobs of the driver** | **195 (213 with map f's sectors)** | **2** |
| perception (detect 10 + tracking 23), reused unchanged | 33 | 33 (same detector) |

**Headline: 195 → 2** tuning parameters for planning and control, or **213 → 2** counting map f's sectors. Both drivers use the stack's own perception (33 shipped parameters), which I did not touch.

The census is conservative:
- 21 items are borderline; the strict lower bound is 174;
- about 25–30 hard-coded constants in the stack's node code are not counted;
- the list of next's fixed resolutions is in §1.4.

## 7. What failed on the way (development log, tuning seeds only)

1. **Pure pursuit with a tyre-lag look-ahead:** worse corner cutting on tight tracks. Reverted.
2. **A feed-forward plus pole-placement path tracker:** each plan starts at the measured state, so the tracker sees no error. It reads the plan's curvature only mid-transition, and the car never converges (Zeno). Starting plans from the previous plan's state (Werling 2010) instead locked into snaking plans at walking pace. Reverted to pure pursuit. The pole-placement law is kept only in the filter's backup, whose reference (the raceline) is fixed.
3. **Re-anchoring the kept plan to the measured offset:** this absorbed the drift into the plan. Fixed by never re-storing a kept profile.
4. **Progress-at-fixed-time objective:** myopic. Replaced by arrival time at a common end point.
5. **Lateral targets from the narrowest corridor ahead:** no target reached the free side of a box. Fixed by taking the widest corridor.
6. **Unlimited braking in the filter's backup:** it spun the car itself (§2.3).
7. **The detector's box size** under-estimated boxes. Replaced by raw scan points.

## 8. Prototype 2: sampling planner (MPPI) with the same objective

`next:{"planner":"sampling"}` replaces the lattice with MPPI (G. Williams, A. Aldrich, E. Theodorou, JGCD 2017, written from the paper). It has the same constraints, folded into the cost (`L_track` per violated step), and minus progress as the objective. It runs on a kinematic bicycle with the steering slew. The data-driven choice between the two is in RESULTS §2.

## 9. Racecraft additions

**Scenarios (bench):**
- `opp0.85` / `opp0.9` / `opp0.95`: the pp opponent at near-equal pace.
- `def<k>`: a scripted **defender** (`unicorn-next/src/defend.rs`, a bench prop).
  - It drives the reference line at k × its speed with pure pursuit.
  - When a car is between one car length and `trigger` = 3 m behind it, it moves `cover` = 0.4 m towards the inside of the next corner (the largest |κ| within 15 m), slewed at 1 m/s laterally and clipped to the track width.
  - It never moves over on a car that is already alongside.
  - It uses ground truth, as a scripted opponent may.
- `--h2h-start grid`: a staggered grid, the leader 0.8 m ahead on the left (+0.3 m), the follower on the right.

**Per-pass metrics** (`RaceStats::passes`, `runner.rs::pass_info`):
- the following gap before the attack (median and minimum over 5 s);
- location: straight, or corner entry / apex (±1 m) / exit, where a corner is `|κ_ref| ≥ 0.1 1/m`;
- side: inside or outside relative to the corner;
- braking point vs the reference profile's braking point for that corner, in metres later;
- minimum lateral separation while overlapping;
- contacts, as before.

**Not done:** the one-step best response to the opponent's predicted line (Liniger & Lygeros style). The opponent is predicted, not optimised against.

**Physics caveat:** the f110 single-track model has no aerodynamics, so there is no slipstream. Following closely gains only position (being close when a pass opens), never speed.

## 10. Code and licences

**New crate `crates/unicorn-next`** (MIT, like the workspace):
- modules: `physics`, `line`, `lattice`, `sampling`, `predict`, `world`, `filter`, `track`, `policy`, `lib`;
- tests: `tests/behaviour.rs` plus unit tests;
- no new external dependency (clarabel 0.11 is already locked in the workspace).

**Hooks:**
- `unicorn-zoo` `slots.rs`: `Policy` gained default methods `plan`, `detections`, `detector_name`, `diagnostics` and `take_events`, and `Driver` delegates to them. The defaults return exactly what `Driver` returned for policies before, so existing drivers are unchanged.
- `unicorn-bench`:
  - `build_all` first asks `unicorn_next::build`;
  - the runner forwards `take_events` to the replay and stores a driver's `stats` in `RunRecord::driver_stats` (filter intervention counts);
  - the CLI accepts the new names;
  - new example `next_trace.rs` (per-tick trace on any track).

All code was written from the cited papers. No GPL code was used; the f1tenth tracks are used as data only.

## 11. Changes after the checkpoint (improvement rounds; RESULTS "Rounds")

None of these adds a knob. Each follows from a measured failure.

**Round 1: RSS and perception uncertainty.**
- The RSS limit keeps negative gaps (`v² ≤ 2 a_e (gap + v_o²/(2 a_o))`), so the car drops back when inside the margin.
- Moving objects are inflated by 2σ of the tracker's s/d covariance, and RSS uses the 2σ-low speed (`Agent::vs_low`).

**Round 2: prediction and cut-in.**
- The opponent follows the reference line at its observed offset and at the observed fraction of the reference speed profile (`Agent::times`). It brakes for and accelerates out of corners.
- The lateral footprint widens with the predicted path's heading.
- RSS cut-in rule: entering the lane ahead of an object that is not in the ego's lane now must leave it `car lengths + margin + (v_o² − v²)/(2 a_o)`.
- The infeasible fallback ranks corridor (wall) violations before predicted overlaps.
- Telemetry states are modes only: RACE, FOLLOW, PASS_L, PASS_R, CRAWL, `|FILTER`.

**Round 3: static crawl, lateral prediction, defender v2.**
- **Crawl.** When every full-margin candidate is blocked by a static object, the lattice re-plans:
  - static points need only the filter's physical tolerance (2σ range noise + ½ map cell), and the corridor widens by the clearance given up;
  - speed is capped at `√(2 a_brake (margin − tol))`, so the car can stop within that clearance.
- **Lateral prediction.** A tracked lateral velocity beyond 2σ of its estimate is extrapolated, clamped to the track width.
- **Defender v2** (bench prop): it never moves towards a car that is alongside.

**Round 4: online actuation-delay identification** (`SafetyFilter::identify_delay`).
- **Method.** Each tick, the filter predicts one control period ahead from the previous measured state under each candidate delay D = 1…4 control periods, using its own vehicle model and command history. It keeps exponentially forgotten (~1 s) sums of squared yaw-rate errors and uses the delay with the smallest sum.
- **Where it is used:** the rollouts apply the actual command queue (steering D periods late, speed D − 1), and the tracker propagates the pose by the same delay.
- **Why.** The delay is a physical property of the platform, now measured rather than assumed. In the bench, an added 40 ms reproduced the live wall crash.

## 12. Round 10: real-car robustness

The goal is the real car (`docs/next/REAL_CAR.md`). No knob is added. One measured parameter is added: `loc_sigma`, the localization σ.

**Timing.**
- **Scan-time pose (`world::pose_at_scan`).** The odometry is back-propagated to the scan stamp with its own twist (at most 0.2 s). The world model and the detector both use this pose. The detector keeps the current time, so its own 25 ms timer and its reuse of the last measurement work as on the stack.
- **Robust certification (`filter::delay_range`).** A command is certified at both ends of the central 80 % range of the per-tick best-fitting delay over the last second, not only at the identified delay.

**Static points (`world::Persist`).**
- **Persistence:** a non-wall return is a static obstacle only if each of the two previous distinct scans had one within one 0.1 m cell, in the map frame. This rejects spurious returns. Two scans are not enough at 1 % false returns.
- **Static override:** the tracker may label a parked box as moving (under pose noise it does). If the point cluster near such a detection has its centroid within `3·loc_sigma` of a centroid from 0.2 s ago, the cluster is static.
  - The test is per detection, not per point. Per point, a passing car's side face looks persistent, and that cost half the passes in the held-out run.
- **Wall band:** returns within `2·cell + 2·range noise + 2·loc_sigma` of a mapped wall are the wall.

**Speeds of other cars (`predict::SpeedCheck`).** A moving track's along-track speed is measured from its positions at new scans over ≥ 0.2 s, and caps the tracker's speed. Under white pose noise the tracker's speed of a car ahead is badly wrong. Assuming it slower is the safe side for following and for RSS.

**Platform model (`Physical::platform`).** The filter's rollouts use a proportional speed loop with measurable gains (`kp_acc`, `kp_brake`; default: the sim's law, bit-identical) and a bang-bang servo.

**Bring-up:** `v_cap` caps the speed profile, and not the model.

**Tried and reverted:**
- **Online steering-bias identification:** the yaw-rate residual is dominated by tyre-model error.
- **Track coasting** through detection dropouts: no gain.
- **Per-point static override:** replaced by the per-detection centroid test.

## 13. Round 11

No knob is added. Both new constants are fixed, with their rationale given in REAL_CAR.md §1(c).

**Isolated-return rejection (`world::World::build`).** A non-wall return is a static candidate only if an adjacent beam's range is within `NEIGHBOUR_DR` = 0.2 m. Real objects span several beams; a spurious return (dust, sunlight, multipath) is one. Persistence alone let random false returns near a slow car recur in neighbouring cells.

**Stuck escape (`policy::NextPolicy::act`).**
- **Trigger:** stopped with no feasible plan for 1 s.
- **Action:** reverse straight at 0.5 m/s for 1 s, then plan again. A steered reverse swings the nose into the object.
- **Filter:** it certifies a commanded reverse as it certifies any command. Before round 11 it clamped every candidate speed to ≥ 0, so only its own deadlock escape (which needs a forward request) could reverse.

**Tried and reverted:**
- **Online speed-lag identification:** with the speed lead, the crawl response time, the bilinear clearance grid and the creep stop fixes. No gain beyond noise in motor lag, and a regression in pose lag.
- **Free-space carving of the occlusion shadow** and **crawl targets over the widened corridor:** no change on the narrow-track static boxes.
