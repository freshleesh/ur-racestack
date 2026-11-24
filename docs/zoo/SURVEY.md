# Algorithm Zoo Survey: RoboRacer / F1TENTH

Survey date: 2026-11-07. Method: web research only (GitHub pages, raw LICENSE files, arXiv, project docs). I downloaded and ran no code.

**Verification legend**
- **[L✓]**: license read from the raw `LICENSE` file in the repo.
- **[L~]**: license taken from the GitHub sidebar or README only. The LICENSE file could not be fetched.
- **[L?]**: no LICENSE file found. Treat as *all rights reserved* (not reusable as code) until the authors confirm a license.
- **[unverified]**: a claim I did not confirm from a primary source in this session.
- ⚠️ **GPL/LGPL**: copyleft. Do not vendor or port line by line into the Apache/MIT Rust crates.

**Context for the recommendations.** `unicorn-sim` already uses the f1tenth_gym v0.2 convention. It runs `N` agents with control `[steer, speed]` per agent, an internal PID to acceleration and steering velocity, a two-step steering delay, a 1080-beam / 4.7 rad scan, and collision flags. `unicorn-core` already defines `Odom`, `LaserScan`, `Wpnt` (s, d, x, y, d_left, d_right, psi, kappa, vx, ax), `Obstacle` (Frenet s/d plus velocity and variance) and `AckermannCmd`. The existing crates already hold ported L1/MAP, FTG, ABD detection/tracking, spliner and similar. The recommendations below assume these types.

---

## 1. Controllers (tracking a global or local waypoint line)

| Algorithm | Reference implementation | License | Lang / deps | I/O | Solver | Maturity | Recommendation |
|---|---|---|---|---|---|---|---|
| **MAP (Model- and Acceleration-based Pursuit, L1 + lateral-acc lookup table)** | ForzaETH race_stack `controller/map` — https://github.com/ForzaETH/race_stack ; paper https://arxiv.org/abs/2209.04346 | MIT [L✓] (race_stack root LICENSE, "Copyright (c) 2024 ForzaETH"; the `ros2-humble` branch `controller/LICENSE` is also MIT [L✓]) | Python (ROS 1 noetic `main`; ROS 2 humble branch) | odom (speed, accel), waypoints with vx and kappa, lateral error, opponent gap for trailing → steer and speed | none (lookup table, needs a steer→lat-acc table from sys-ID) | Raced (ForzaETH, JFR paper https://arxiv.org/abs/2403.11784) | **Already ported** (`unicorn-control/l1.rs`). Make it the zoo's reference controller. |
| **Pure Pursuit** | ForzaETH `controller/pp` (MIT [L✓]). Also the f1tenth course labs. Original algorithm: Coulter, CMU-RI-TR-92-01 (1992) [unverified URL] | MIT | Python | pose + waypoints → steer, (speed from waypoints) | none | Classic | **Reimplement** (about 50 LOC). Add a fixed-lookahead PP and a speed-adaptive PP. |
| **Stanley** | Hoffmann, Tomlin, Montemerlo, Thrun, "Autonomous automobile trajectory tracking…" ACC 2007 [unverified; no F1TENTH-specific reputable repo checked] | n/a | — | front-axle pose + path → steer | none | Classic | **Reimplement from the paper.** |
| **Kinematic MPC (linearised QP)** | f1tenth Lab 7 template — https://github.com/f1tenth/f1tenth_lab7_template | MIT [L~ sidebar] | Python (CVXPY+OSQP) or C++ (OSQP-Eigen) | `/ego_racecar/odom`, waypoint CSV (x, y, yaw, v) → `/drive` (Ackermann). State `[x,y,θ,v]`, input `[a,δ]`, forward Euler, linearised | **OSQP** | Course scaffold (the student fills it in) | **Port to Rust** using the `osqp` crate (official Rust bindings, Apache-2.0 [unverified]) or `clarabel` (pure Rust). This is the easiest MPC to port. |
| **Kinematic MPC (KMPC) and single-track Pacejka MPC (STMPC)** | ForzaETH `controller/mpc` (ROS 1 `main` only; the `ros2-humble` controller folder lists only MAP, PP and FTG) | MIT [L✓] | Python + acados (`single_track_mpc/acados_settings.py` seen in tree) | Frenet/odom state + global waypoints → steer, speed | **acados** (casadi for model definition [unverified]) | Used in the ForzaETH stack as an alternative to MAP | **Call acados-generated C via FFI.** Write the OCP in Python once, check in the generated C, and wrap it with `bindgen`. Alternatively reimplement STMPC as an SQP over OSQP/Clarabel. |
| **MPCC (Model Predictive Contouring Control)** | Liniger et al. — https://github.com/alexliniger/MPCC | Apache-2.0 [L~ sidebar + README] | C++ (hpipm, Eigen) and Matlab | full dynamic bicycle state + progress θ, track spline → duty, steer, v_θ | **HPIPM** | About 1.9k stars, research reference, no releases | **Port the formulation.** Use either HPIPM through FFI (BSD-2 [unverified]) or a Rust QP. A second MPCC lives in f1tenth_benchmarks (CasADi+IPOPT, Apache-2.0, below). |
| **MPPI** | f1tenth Lab 8 template — https://github.com/f1tenth/f1tenth_lab8_template | MIT [L✓] (© 2022 xLab for Safe Autonomous Systems) | Python + **JAX** only ("no solver to install") | `/ego_racecar/odom` (state `[x,y,θ,v]`), waypoint CSV with velocity; `/scan` optional → `/drive` | none (sampling) | Course scaffold | **Reimplement in Rust** (rayon over samples, reusing `unicorn-sim::dynamics` as the rollout model). This is the best fit for a Rust zoo. |
| MPPI (other) | f1tenth_gym_jax ships an MPPI example — https://github.com/f1tenth/f1tenth_gym_jax ; Shield-MPPI (MPPI + CBF, C++ ROS 2) — https://github.com/vaithak/f1tenth_shield_mppi ; LP-MPPI paper, real F1TENTH tests — https://arxiv.org/abs/2503.11717 ; MPPI-Generic (CUDA C++) — https://github.com/ACDSLab/MPPI-Generic | gym_jax MIT [L✓]; shield_mppi **[L?]**; LP-MPPI no code found; MPPI-Generic not checked | — | — | — | Shield-MPPI: course project (17 commits) | Use as **design references** only. Treat LP-MPPI as an optional sampling variant (paper-only). |
| **Residual RL on top of PP (RLPP)** | ForzaETH — https://github.com/ForzaETH/rlpp (deprecated; code moved to fork `ForzaETH/f1tenth_gym` branch `paper/rlpp`); ICRA 2025 "A Residual Method for Zero-Shot Real-World Autonomous Racing on Scaled Platforms" | **[L?]** (none shown on rlpp page) | Python [unverified framework] | PP output + obs → residual steer | — | Research | Treat as a **later Policy-slot entry**. Reimplement from the paper once a Rust RL inference path exists. |

**Waypoint generation (supports every controller).** TUM global_racetrajectory_optimization — https://github.com/TUMFTM/global_racetrajectory_optimization — is ⚠️ **LGPL-3.0 [L✓]**. It is Python (quadprog for min-curvature; CasADi 3.5.1 for min-time per `requirements.txt` [L✓ file read]). Its output CSV is `s_m,x_m,y_m,psi_rad,kappa_radpm,vx_mps,ax_mps2`, which is the same field set as `Wpnt`. ForzaETH `gb_optimizer` builds on it. **Recommendation:** run it offline as an external tool and keep it out of the Rust tree. Its output data files are fine to use. If a Rust min-curvature solver is wanted, reimplement it from Heilmeier et al. 2019 (paper).

---

## 2. Reactive (scan-only, mapless)

| Algorithm | Reference | License | I/O | Recommendation |
|---|---|---|---|---|
| **Follow-the-Gap** | ForzaETH `controller/ftg` (MIT [L✓]). f1tenth Lab 4 (gap follow). Sezer & Gokasan, "A novel obstacle avoidance algorithm: Follow the Gap Method", RAS 2012 [unverified URL]. Also in f1tenth_benchmarks (Apache-2.0). | MIT / Apache | scan (+ speed) → steer, speed | **Already ported** (`unicorn-control/ftg.rs`). Add a "vanilla Lab-4" variant (safety bubble around the nearest point, max gap, best point) as a baseline. |
| **Disparity Extender** | N. Otterness (UNC), blog post "The Disparity Extender Algorithm, and F1/Tenth", Apr 2019 — https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html (cited by several teams; I did not open it and found no canonical repo) | **[L?]** for any code | scan → steer, speed | **Reimplement from the blog description**: find disparities between adjacent beams, extend them by half the car width, steer to the farthest beam, with speed scaled by forward distance. |
| **Wall following (PID on distance-to-wall)** | f1tenth Lab 3 (course material; template repo not checked) | — | scan → steer, speed | **Reimplement** (trivial). Useful as a sanity baseline. |
| Artificial potential field | Mentioned as future work in f1tenth_benchmarks | — | scan → steer | Optional and low priority. |

Reactive algorithms are short and widely published. Reimplementing them from the description avoids every licensing question.

---

## 3. Perception: 2D-lidar opponent detection and tracking

| Algorithm | Reference | License | Lang / deps | I/O | Recommendation |
|---|---|---|---|---|---|
| **Adaptive Breakpoint Detector + rectangle fit + Kalman tracker** | ForzaETH `perception/abd_tracker` — https://github.com/ForzaETH/race_stack/tree/main/perception | MIT [L✓ root] | Python, ROS | scan + Frenet (s, d) + track boundaries + global waypoints → obstacles in (s, d) with vs, vd, variances, static/dynamic flag | **Already ported** (`unicorn-perception/detect.rs`, `tracking.rs`). Reference Detector. |
| DATMO (ABD + L-shape + KF, the ForzaETH detector's inspiration) | https://github.com/kostaskonkk/datmo | BSD-2-Clause [L✓] (© 2019 Kostas Flou) | C++, ROS 1 | scan → tracked boxes | **Port the L-shape fit and multi-hypothesis parts if needed.** It is permissive. |
| **TinyCenterSpeed** (learned, center-based detection + speed) | https://github.com/ForzaETH/TinyCenterSpeed ; paper https://arxiv.org/abs/2504.08655 | MIT [L~ README statement; LICENSE file not fetched] | Python/ROS 1; ML framework not stated on page [unverified] | `/scan`, `/global_waypoints`, `/car_state/odom_frenet` → obstacle markers (optional KF) | **Export the model to ONNX and run it via `ort`** (onnxruntime Rust bindings) or `tract` (pure Rust). Reimplement the pre/post-processing in Rust. This becomes the zoo's second Detector. |
| DBSCAN / Euclidean clustering | generic. `unicorn-perception` already has `DbscanDetector`. | — | scan → clusters | Keep as a baseline Detector. |
| JCBB + ICP model-free tracker | mlab-upenn ISP2021 — https://github.com/mlab-upenn/ISP2021-object_detection | ⚠️ **GPL-3.0** [L~ sidebar] | Python 3.7, numba, gym v0.2; no ROS (template only) | scan → tracks | **Do not port the code.** If wanted, reimplement from Wang/Posner/Newman. Low priority. |
| Opponent trajectory prediction (GP) for overtaking | ForzaETH predictive-spliner — https://github.com/ForzaETH/predictive-spliner ; paper https://arxiv.org/abs/2410.04868 | **[L?]** (no LICENSE in repo listing; it is a submodule of the MIT race_stack, which does not automatically license it) | ROS 1 | opponent obstacles → predicted trajectory → overtaking spline | `unicorn-prediction` / `unicorn-overtake` appear to cover this already. **Confirm the license with ForzaETH** before any further line-by-line port. |

---

## 4. End-to-end and learning-based policies

| Algorithm | Reference | License | Framework | I/O | Recommendation |
|---|---|---|---|---|---|
| **TinyLidarNet** (1D-CNN imitation learning, 3rd at the 12th F1TENTH GP) | https://github.com/CSL-KU/TinyLidarNet ; paper https://arxiv.org/abs/2410.07447 (IROS 2024) | ⚠️ **[L?] no LICENSE file** in the repo root | TensorFlow (int8 TFLite variant), ROS Noetic; dataset of bags included | downsampled 2D scan → steer, speed | **Reimplement the architecture from the paper**, which is small. Train it on data we log in `unicorn-sim` (expert = MAP), then run inference in Rust with `tract`/`ort` or a hand-written 1D conv. Do not redistribute their weights or dataset without permission. |
| **TD3 / SAC with Trajectory-Aided Learning reward** | Evans et al., RA-L 2023 — https://github.com/BDEvan5/TrajectoryAidedLearning ; paper https://arxiv.org/abs/2306.07003 | MIT [L~ sidebar] | Python (PyTorch [unverified]) | last 2 scans + speed → steer, speed | **Train in Python (or on our sim through a gym-style FFI/PyO3 binding) and export to ONNX.** The Policy slot only does inference. |
| PPO baselines (JAX) | f1tenth_gym `dev-jax` branch (updated 2026-09-04) and f1tenth_gym_jax ship PPO training plus `trained_models_ppo` | MIT [L✓] | JAX, uv, Python 3.11–3.13 | scan/noscan env variants → `[steer_cmd, long_cmd]` | **Use as the reference RL baseline.** Export the policy params, then run inference in Rust (MLP via `ndarray` or `candle`). Make sure our observation layout matches theirs. |
| End-to-end lidar PPO | meraccos — https://github.com/meraccos/f1tenth_reinforcement_learning ; paper https://arxiv.org/abs/2309.00296 | MIT [L✓], but the file is the f1tenth_gym authors' copied LICENSE (© Auckley, O'Kelly, Sinha, Zheng), so the authorship of the RL code is unclear | Python, SB3 [unverified] | scan → actions | Use as a reference only. |
| Dreamer (model-based RL) | CPS-TUWien racing_dreamer — https://github.com/CPS-TUWien/racing_dreamer ; paper https://arxiv.org/abs/2103.04909 | ⚠️ **[L?] no LICENSE file**; repo archived on 2025-02-08 | TF 2.3, Python 3.7 | lidar/occupancy → actions | **Skip** for v1. It is unlicensed, archived and heavy. |
| Residual PP (RLPP) | see §1 | [L?] | | | Later. |
| Learned PP tuning via PPO | arXiv 2602.18386 (2026): PPO picks the PP lookahead and steering gain | paper | SB3 + f1tenth_gym | obs → PP params | Optional "meta-controller" entry. Reimplement from the paper. |

---

## 5. Benchmarking, tracks and simulators

### 5.1 Benchmark suites and metric conventions
- **f1tenth_benchmarks** (Evans et al., "Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks", https://arxiv.org/abs/2402.18558) — https://github.com/BDEvan5/f1tenth_benchmarks — **Apache-2.0 [L✓]** (`LICENSE.md` on `master`). It is Python and depends on `trajectory_planning_helpers` (TUM, ⚠️ LGPL-3.0 [unverified for that repo]) and CasADi/IPOPT for MPCC. It includes PF localisation, min-curvature plus PP, MPCC, FTG, SAC/TD3 end-to-end, and local-map MPCC/PP.
  - **Protocol** (from paper v2): f1tenth_gym single-track model, 100 Hz dynamics, 25 Hz planning, **10 laps per test from random centreline start points, seeded**, friction 0.9, true pose for the classical benchmark. Maps are **AUT, ESP, GBR, MCO** (rescaled F1 circuits, constant width).
  - **Metrics:** mean lap time over completed laps, **completion rate**, **progress** before crash (for learning agents), localisation error in cm, compute time, plus qualitative speed/slip/path plots.
  - **Recommendation:** adopt this protocol as our "time-trial" scenario so results are directly comparable to the paper.
- **TAL paper protocol:** 100k training steps, average of 20 test laps, 5 seeds per experiment.
- **ForzaETH JFR paper** (https://arxiv.org/abs/2403.11784): reports lap time, lateral error and head-to-head overtaking results. Use it as the convention source for head-to-head metrics (overtake success rate, time to overtake) [metric names not verified line by line].
- **Predictive Spliner paper** reports "% of own speed while overtaking" and overtake success rate (83.1 %, 84.5 %).

### 5.2 Track sets
| Source | License | Content | Use |
|---|---|---|---|
| f1tenth_racetracks — https://github.com/f1tenth/f1tenth_racetracks | ⚠️ **GPL-3.0 [L✓]** | 23 F1/DTM tracks, scaled 1:10, 2.20 m width. `png+yaml` maps, centerline CSV `x_m,y_m,w_tr_right_m,w_tr_left_m`, raceline CSV `s_m;x_m;y_m;psi_rad;kappa_radpm;vx_mps;ax_mps2` | **Do not vendor into the repo.** Have the benchmark tool download or point to a local checkout at run time and keep it as external data. (Whether GPL attaches to map data is legally unclear; staying external avoids the question.) |
| TUMFTM racetrack-database — https://github.com/TUMFTM/racetrack-database | ⚠️ **LGPL-3.0 [L~ sidebar]** | 25 full-scale tracks, centerline + widths, min-curvature racelines | Same approach: external data. |
| f1tenth_gym `maps/` and the gym_jax map cache / random track generator | MIT [L✓] | Spielberg, Levine etc.; gym_jax has a random track generator | **Preferred for in-repo test fixtures** (permissive). The random generator is useful for generalisation tests. |
| rbsf_worlds | **Not found.** I could not locate a repo by that name. Ask the requester for the URL. | — | — |
| f1tenth_benchmarks `maps/` (AUT/ESP/GBR/MCO) | Apache-2.0 (repo), but the derived track data likely comes from the GPL/LGPL sources above [unverified] | — | Use externally for paper-comparable runs. |

### 5.3 Simulators (multi-vehicle)
- **f1tenth_gym** — https://github.com/f1tenth/f1tenth_gym — MIT [L✓]. Multi-agent (stepped simultaneously). The `main` branch was last updated 2025-06-09. Active branches as of the survey date: **`dev-jax` (2026-09-04)**, `dev-features` (2026-08-21), `dev-humble` (2026-05-12), `dev-dynamics` (2025-11-24), `v1.0.0` (2024-09-17). `unicorn-sim` mirrors the v0.2 semantics.
- **f1tenth_gym_jax** — https://github.com/f1tenth/f1tenth_gym_jax , docs https://f1tenth-gym-jax.readthedocs.io — MIT [L✓]. A JAX fork that is deterministic and vmap/scan-able, with N agents (`agent_0..N-1`), kinematic and dynamic single-track models plus a low-speed branch, scan/noscan and collision/nocollision env IDs, progress rewards, action modes `acceleration+steeringvelocity` / `velocity+steeringangle`, and PPO + MPPI examples. The README says it is "under active development" (9 stars). **This is the closest thing to an official multi-agent RL sim as of late 2026.** Recommended as the **cross-validation target**: run identical scenarios in `unicorn-sim` and gym_jax and compare trajectories.
- **f1tenth_gym_ros** — https://github.com/f1tenth/f1tenth_gym_ros — MIT [L~]. ROS 2 Foxy bridge, **1 or 2 agents** (`/opp_scan`, `/opp_racecar/odom`, `/opp_drive`).
- **AutoDRIVE** (official RoboRacer Sim Racing League simulator per the ICRA 2026 resources page https://icra2026-race.roboracer.ai/roboracer_resources.html) — https://github.com/Tinker-Twins/AutoDRIVE — **BSD-2-Clause [L✓]** (simulator branch). It is a Unity 3D digital twin with single and multi-agent racing (AI vs AI, human vs AI) and Python/C++ devkit APIs. It is not a fast headless batch sim, so use it for final visual/fidelity checks only. Unofficial macOS "multi-track" builds exist (Udog-ILLINOIS/AutoDRIVE releases); I did not verify their license.
- **Official RoboRacer multi-agent benchmark:** I found **no official RoboRacer benchmark suite or new official multi-agent sim** beyond f1tenth_gym / gym_jax / AutoDRIVE as of 2026-11 [searched, not exhaustive]. The ACC 2026 "MADGames" event is a workshop, not a benchmark.

---

## 6. Proposed shortlist for the first zoo release (11 entries)

| # | Slot | Algorithm | Source of truth | Effort |
|---|---|---|---|---|
| 1 | Controller | **MAP / L1** (existing) | ForzaETH (MIT) | done, wrap it |
| 2 | Controller | **Pure Pursuit** (fixed and speed-scaled lookahead) | Coulter 1992 / ForzaETH pp | S |
| 3 | Controller | **Stanley** | Hoffmann et al. 2007 | S |
| 4 | Controller | **Kinematic linear MPC** (OSQP or Clarabel) | f1tenth Lab 7 formulation (MIT) | M |
| 5 | Controller | **MPPI** (kinematic or ST rollouts, rayon) | f1tenth Lab 8 formulation (MIT) | M |
| 6 | Controller | **MPCC** (dynamic bicycle, SQP over QP) | Liniger MPCC (Apache-2.0) / f1tenth_benchmarks | L. If schedule is tight, stretch goal or v1.1. |
| 7 | Reactive | **Follow-the-Gap** (existing + Lab-4 vanilla) | ForzaETH ftg (MIT) | done / S |
| 8 | Reactive | **Disparity Extender** | Otterness 2019 blog | S |
| 9 | Reactive | **Wall follower (PID)** | f1tenth Lab 3 | S |
| 10 | Detector | **ABD + KF tracker** (existing) and **DBSCAN** baseline | ForzaETH (MIT) / DATMO (BSD-2) | done, wrap it |
| 11 | Policy | **TinyLidarNet-style 1D-CNN** (IL from MAP expert) and a **PPO MLP** (gym_jax-compatible) via ONNX/`tract` | paper reimplementation; gym_jax (MIT) | M |

Deferred: STMPC via acados FFI, TinyCenterSpeed (pending an ONNX export and LICENSE-file confirmation), RLPP and predictive spliner (unlicensed; ask ForzaETH), Dreamer (skip).

---

## 7. Slot and interface sketch

These traits are ROS-free and live in a new `unicorn-zoo` crate (or in `unicorn-core::zoo`). They take the existing `unicorn-core` types. Every slot is `Send` and stateful (`&mut self`), with an explicit `reset`. Time comes from `obs.stamp`, never the wall clock, so runs are deterministic.

```rust
use unicorn_core::{msgs::{Odom, LaserScan, Obstacle, AckermannCmd}, wpnt::{Wpnt, GlobalWaypoints}};

/// Everything a slot may read on one tick. Built by the benchmark runner (from unicorn-sim)
/// or by a thin ROS 2 node (from topics). Borrowed, so there is no per-tick allocation.
pub struct Obs<'a> {
    pub stamp: f64,
    pub odom: &'a Odom,                 // map-frame pose + body velocities
    pub frenet: Option<FrenetState>,    // s, d, vs, vd w.r.t. the global raceline (runner computes it)
    pub scan: &'a LaserScan,
    pub global: &'a GlobalWaypoints,    // static per track
    pub obstacles: &'a [Obstacle],      // Detector output (or ground truth in "oracle" mode)
}
pub struct FrenetState { pub s: f64, pub d: f64, pub vs: f64, pub vd: f64 }

/// Static per-run info: vehicle params, track, control rate.
pub struct SlotCtx<'a> { pub vehicle: &'a VehicleParams, pub track_name: &'a str, pub dt: f64 }

pub trait Detector: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn detect(&mut self, obs: &Obs) -> Vec<Obstacle>;   // Frenet-tagged, with vs/vd if tracked
}

/// Produces the path the controller tracks (global raceline, spliner overtake, frenet sampler…).
pub trait Planner: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn plan(&mut self, obs: &Obs) -> LocalPlan;
}
pub struct LocalPlan { pub wpnts: Vec<Wpnt>, pub mode: PlanMode }  // e.g. Race / Trail / Overtake
pub enum PlanMode { Race, Trail { gap_target: f64 }, Overtake }

/// Tracks a LocalPlan. MAP, PP, Stanley, MPC, MPPI, MPCC.
pub trait Controller: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd;
    fn diagnostics(&self) -> Diagnostics { Diagnostics::default() } // solve time, iters, predicted traj
}

/// Bypasses Planner+Controller: reactive (FTG, disparity, wall follow) and learned (TinyLidarNet, PPO).
pub trait Policy: Send {
    fn name(&self) -> &'static str;
    fn reset(&mut self, ctx: &SlotCtx);
    fn act(&mut self, obs: &Obs) -> AckermannCmd;
}

/// What the benchmark runner instantiates per car.
pub enum Driver {
    Stack { detector: Box<dyn Detector>, planner: Box<dyn Planner>, controller: Box<dyn Controller> },
    EndToEnd(Box<dyn Policy>),
}

/// Registry so CLI/YAML can say `controller: mppi { samples: 1024 }`.
pub fn build_driver(spec: &DriverSpec) -> anyhow::Result<Driver>;
```

Notes:
- **Actuation.** `AckermannCmd` (steer, speed) maps directly onto `unicorn-sim`'s `[steer, speed]` controls and onto the ROS `/drive` topic. For gym_jax cross-checks use its `velocity+steeringangle` mode.
- **Rates.** The runner calls slots at the configured control rate (default 25 Hz to match Evans et al.) while the sim steps at 100 Hz, holding the last command (zero-order hold).
- **Oracle switches.** These are per-run flags that substitute ground truth for pose/Frenet (bypassing the PF) and for obstacles (bypassing the Detector), so controllers are compared without perception noise. This mirrors the "true pose" setting in the benchmark paper.
- **Non-Rust entries.** Learned policies load `.onnx` through `tract`/`ort`. acados-based MPC links generated C. A "keep Python behind a topic" entry is just a ROS 2 node outside the runner and is not benchmarked in-process.

---

## 8. Benchmark metrics

**Scenarios:** (a) time trial, single car; (b) static obstacles placed on the raceline; (c) slow opponent (opponent = PP at k·v_raceline, k ∈ {0.5, 0.7, 0.9}); (d) head-to-head, symmetric; (e) robustness sweeps over friction μ ∈ [0.5, 1.0], scan noise, actuation delay, and control rate.

**Per-run protocol:** 10 laps from seeded random centreline starts (Evans et al.). Report mean ± std over seeds.

| Category | Metric |
|---|---|
| Performance | best and mean lap time (completed laps only); avg speed; lap time vs raceline estimate (`est_lap_time` ratio) |
| Reliability | **completion rate**; **collisions** (wall vs car, from `collision_idx`); progress at crash (fraction of track); off-track time |
| Tracking | mean, max and RMS lateral error to the plan and to the global raceline; heading error; velocity tracking error |
| Comfort / actuation | steering rate RMS, longitudinal jerk, saturation fraction; max slip angle (ST model) |
| Racing (multi-car) | **overtake success rate**, time/distance to complete an overtake, overtakes per lap, "% of own speed while overtaking" (Predictive Spliner convention), time spent trailing, gap-keeping error in trailing mode, collisions caused vs suffered, final position |
| Perception (Detector slot) | precision/recall vs sim ground truth at fixed distance gates; position RMSE in (s, d); velocity RMSE (vs, vd); track ID switches; latency |
| Compute | per-tick wall time p50/p95/p99 and deadline misses at the target rate; for MPC/MPPI, solver iterations and failures |
| Generalisation (Policy slot) | train-map vs held-out-map completion and lap time (TAL/benchmarks convention); results on gym_jax random tracks |

**Output:** one JSONL record per (driver, scenario, track, seed), plus CSV summaries and an HTML leaderboard. Also log the git SHA, sim config and parameters, so every row can be reproduced.

---

## 9. Licensing summary

| ⚠️ Copyleft or unknown | Status | Action |
|---|---|---|
| f1tenth/f1tenth_racetracks | GPL-3.0 [L✓] | external data only |
| TUMFTM global_racetrajectory_optimization | LGPL-3.0 [L✓] | external tool only |
| TUMFTM racetrack-database, trajectory_planning_helpers | LGPL-3.0 [L~ / unverified] | external |
| mlab-upenn ISP2021-object_detection | GPL-3.0 [L~] | don't port |
| CSL-KU TinyLidarNet | no LICENSE [L?] | paper reimplementation only |
| CPS-TUWien racing_dreamer | no LICENSE, archived [L?] | skip |
| ForzaETH predictive-spliner, rlpp | no LICENSE seen [L?] | ask ForzaETH |
| vaithak f1tenth_shield_mppi | none stated [L?] | reference only |
| Disparity extender blog | no code license | reimplement |

Permissive and verified: ForzaETH race_stack (MIT), f1tenth_gym / f1tenth_gym_jax / lab8 (MIT), f1tenth_benchmarks (Apache-2.0), DATMO (BSD-2), AutoDRIVE (BSD-2). Sidebar only: lab7 (MIT), MPCC (Apache-2.0), TrajectoryAidedLearning (MIT), TinyCenterSpeed (MIT via README), f1tenth_gym_ros (MIT).

## 10. Open items I could not verify
- Whether `rbsf_worlds` exists and where it is hosted.
- Whether ForzaETH KMPC also uses acados (only the STMPC `acados_settings.py` was seen) and whether casadi is used for model definition.
- The license *file* (rather than the sidebar) for lab7, MPCC, TAL, TinyCenterSpeed and f1tenth_gym_ros.
- The exact observation layout of f1tenth_gym_jax (the docs page 404'd). Read `Environment Configuration → Observation Layout` before matching the Policy observation.
- TinyCenterSpeed's ML framework and whether its model exports cleanly to ONNX.
- The original-algorithm citation URLs (Coulter 1992, Hoffmann 2007, Sezer 2012, Williams et al. MPPI 2016/2017). These come from background knowledge and were not opened.
