# Algorithm zoo — stage 3

Stage 3 covers the five items requested:
1. **Stage 1 rerun** on the current build (§1).
2. **Robustness sweeps** on held-out seeds (§2).
3. **Obstacle-aware MPC** (`mpc_obs`, §3).
4. **Learned policies**: an imitation-learned TinyLidarNet-style CNN and a PPO MLP, run in Rust through tract (§4).
5. **The full stack on downloaded tracks**, with globalplan-generated racelines (§5).

Results are in `results/zoo/stage3/` and `results/zoo/stage1/`. Run scripts: `zoo/run_stage3.sh`, `zoo/make_stack_maps.sh`, `zoo/learn/{collect.sh, train_tinylidarnet.py, ppo.py}`.

**Testing and code hygiene:**
- `cargo test --release --workspace --no-fail-fast`: 415 passed, 0 failed.
- clippy is clean and fmt applied for `unicorn-zoo`, `unicorn-bench`, `unicorn-zoo-stack` and `unicorn-zoo-learn`.
- No existing crate was modified. The oracle deadlock and the map_test static failure are untouched, as instructed.

**Seed sets:**

| Use | Seeds |
|---|---|
| Tuning | 1000–1004 |
| Robustness | 3000–3004 |
| Evaluation | 0–9 |
| PPO training | its own RNG, on the training tracks only |

## 1. Stage 1 rerun on the current build

The stage-1 leaderboard was rerun with the stage-3 build, which has `serde_json`'s
`float_roundtrip` set workspace-wide (`docs/PORTING.md`, last section). It used stage 1's
settings: 1080 beams, 1-lap opponent runs, MPPI `w_lat` 8. The results are in
`results/zoo/stage1/`, and `docs/zoo/STAGE1.md` §4 now shows the rerun with a note. The old
build's results are kept in `results/zoo/stage1_old_build/`.

128 of 144 groups are bit-identical. The 16 that differ are all MPPI (`mppi`, `mppi_st`) on
the two raceline tracks. Those are the only inputs whose parsing changed (`global_waypoints.json`
floats, up to 1 ulp), and the only drivers that amplify 1-ulp changes: they are sampling-based
and chaotic. Some cells moved by more than n = 10 noise, e.g. `mppi` at k = 0.7 on map_test
went from 7/10 to 2/10. That is the run-to-run spread to expect from MPPI's opponent results.


## 2. Robustness sweeps

**Setup** (`zoo/run_stage3.sh robust` and `robust_obsnoise`):
- Time trial on f, map_test and held-out `f1tenth:Oschersleben`, seeds 3000–3004. The stack runs only on f and map_test.
- One factor at a time from nominal: μ 1.0489, sim scan noise 0.01 m, no added delay, 50 Hz.
- Every driver that completes the nominal time trial somewhere.
- **Drivers keep the nominal vehicle parameters** (`BenchConfig::driver_vehicle`), so none of them knows the swept μ.
- **Delay** queues the commands on top of the sim's own 2-step steering delay.
- **Observation noise** (`--obs-noise`) is added only to the scan the drivers read.

Cells are completed/runs over the 3 tracks, then the mean lap time relative to the same driver's nominal lap on the same track (completed laps only).

| driver | nominal | μ 1.0 | μ 0.7 | μ 0.5 | obs noise 0.05 | obs noise 0.10 | delay 20 ms | delay 40 ms | 25 Hz |
|---|---|---|---|---|---|---|---|---|---|
| map | 15/15 | 15/15 ×1.00 | 14/15 ×1.01 | 10/15 ×1.02 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 14/15 ×1.00 |
| pp | 15/15 | 15/15 ×1.00 | 15/15 ×1.01 | 5/15 ×1.02 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 10/15 ×1.00 | 15/15 ×1.00 |
| stanley | 10/15 | 10/15 ×1.00 | 5/15 ×1.01 | 5/15 ×1.02 | 10/15 ×1.00 | 10/15 ×1.00 | 10/15 ×1.00 | 10/15 ×1.00 | 10/15 ×1.00 |
| mpc | 15/15 | 15/15 ×1.00 | 15/15 ×1.01 | 10/15 ×1.02 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.01 | 15/15 ×1.00 |
| mpc_obs | 15/15 | 15/15 ×1.00 | 15/15 ×1.01 | 10/15 ×1.02 | 11/15 ×1.01 | 10/15 ×1.01 | 15/15 ×1.00 | 15/15 ×1.01 | 15/15 ×1.00 |
| mppi | 15/15 | 15/15 ×1.00 | 14/15 ×1.02 | 10/15 ×1.04 | 14/15 ×1.01 | 15/15 ×1.03 | 15/15 ×1.02 | 15/15 ×1.02 | 8/15 ×0.98 |
| mppi_st | 15/15 | 15/15 ×1.00 | 15/15 ×1.02 | 15/15 ×1.03 | 15/15 ×1.01 | 15/15 ×1.01 | 15/15 ×1.01 | 15/15 ×1.02 | 14/15 ×1.00 |
| ftg | 15/15 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.01 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 |
| disparity | 9/15 | 10/15 ×1.00 | 9/15 ×1.00 | 9/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.31 | 9/15 ×1.02 | 4/15 ×1.03 | 8/15 ×1.01 |
| wall_follow | 15/15 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 13/15 ×1.01 | 7/15 ×1.01 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 |
| unicorn (2 tracks) | 10/10 | 10/10 ×1.00 | 9/10 ×1.01 | 5/10 ×1.01 | 6/10 ×1.11 | 5/10 ×1.04 | 10/10 ×1.00 | 10/10 ×1.00 | 10/10 ×1.00 |
| tinylidarnet | 15/15 | 15/15 ×1.00 | 15/15 ×1.02 | 8/15 ×1.07 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 | 15/15 ×1.00 |
| ppo | 7/15 | 6/15 ×1.00 | 0/15 | 0/15 | 8/15 ×1.00 | 11/15 ×1.00 | 5/15 ×1.00 | 2/15 ×1.01 | 6/15 ×1.00 |

### Reading the robustness results
- **Lap time barely degrades; completion is what breaks.** Completed laps stay within 0–4 % of nominal everywhere, except disparity with noise (×1.31). Drivers either finish at almost the same pace or crash.
- **Friction is the hardest factor.**
  - At μ 0.5 (half the nominal), every raceline tracker loses a third or more of its runs: map 10/15, mpc 10/15, pp 5/15. The raceline speeds were planned for full grip and nobody knows μ.
  - **mppi_st keeps 15/15.** It is not given the true μ either: its single-track rollouts use the nominal value. My guess is that its slower pace (about 1.3× MAP's lap) and its friction proxy (a_lat_max 8) keep it inside the reduced grip. I did not test that.
  - **PPO fails completely at μ ≤ 0.7.** It learned to use the full grip of μ 1.05 (§4).
  - FTG and wall follow are slow enough not to care.
- **Observation noise:**
  - The raceline trackers ignore the scan and are unaffected, as they should be.
  - The scan users are affected: the full stack (6/10 and 5/10), `mpc_obs` (11/15, 10/15) and wall follow (7/15 at 0.10).
  - **The stack and `mpc_obs` are hurt through their detector:** ABD+KF on a noisy scan produces spurious obstacles that the planners react to.
  - TinyLidarNet is unaffected (15/15).
  - Disparity *improves* with noise (9/15 → 15/15). The noise breaks the exact thresholds that make it fail on narrow map_test. I note this but did not investigate.
- **Delay:** pp (10/15) and disparity (4/15) suffer at 40 ms; everything else is at or near nominal at 40 ms.
- **25 Hz control:** only `mppi` suffers (8/15). Its nominal sequence is shifted in model time per control period, and with a 0.04 s period one control step equals one model step, with no fractional slack. I did not tune for it.

**Measurement artefact: sim scan noise.** The sweep also ran the sim's own scan noise at 0.05 and 0.10 m (`robust/noise0.05`, `robust/noise0.10`). That noise also enters `unicorn-sim`'s collision check, a time-to-collision test on the same noisy scan, exactly as in `f110_gym`. So drivers that ignore the scan "crash" with the car 0.05–0.25 m from the line, e.g. `map` on map_test after 0.37 s, and `map` drops to 6/15 at 0.10. Those columns measure the simulator's collision model, not the drivers. The observation-noise columns above are the meaningful noise test.

## 3. Obstacle-aware MPC (`mpc_obs`)

**Formulation.** The plain `mpc` (stage 2) plus linearised half-plane constraints on the predicted positions. All constraints are soft: slack `s ≥ 0` with cost `1000·s + 10000·s²`.
- **Track:** at each stage, `-(d_right - m) ≤ n_tᵀ(p_t - r_t) ≤ d_left - m`, where `n_t` is the reference normal and `m` is the half width plus 0.1 m. This is the convex per-stage track constraint of A. Liniger, A. Domahidi, M. Morari, "Optimization-based autonomous racing of 1:43 scale RC cars", Optimal Control Applications and Methods 36(5), 2015.
- **Obstacles:**
  - each obstacle is a disc of radius `size/2 + half width + 0.35 m`, propagated at its tracked velocity;
  - the non-convex `|p_t - c_t| ≥ R` is replaced by the half-plane through the disc facing the linearisation point, as in C. Liu, C.-Y. Lin, M. Tomizuka, "The Convex Feasible Set Algorithm for Real Time Optimization in Motion Planning", SIAM J. Control Optim. 56(4), 2018;
  - when the linearisation point lies inside the disc, the reference normal towards the roomier side is used;
  - two linearise-and-solve passes per tick.
- **Obstacle source:** the detector slot (default `abd_kf`), or `"obstacles":"scan"` for the nearest scan point per stage.

**Tuning.** On the tuning seeds over f, map_test and Spielberg (`results/zoo/stage3/tuning_mpc_obs*`), only the obstacle clearance mattered:

| `obstacle_margin` | Done |
|---|---|
| 0.15 m | 14/30 |
| 0.25 m | 21/30 |
| **0.35 m** (default) | **22/30** |
| 0.45 m | 21/30 |

Horizon 12, 3 passes and a wider influence radius did not help.

**Leaderboard** (seeds 0–9; `results/zoo/stage3/mpc_obs/`):

| driver | static f | static map_test | static Oschersleben | static Montreal | k0.5 f | k0.5 Osch. | k0.7 Osch. | k0.9 Montreal |
|---|---|---|---|---|---|---|---|---|
| mpc | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 | 0/10 |
| **mpc_obs** (abd_kf) | **10/10** | **8/10** | **9/10** | 1/10 | **8/10** P0.9 | 4/10 | 4/10 | 4/10 |
| mpc_obs + oracle | 10/10 | 4/10 | 10/10 | 0/10 | 8/10 | 1/10 | 5/10 | 2/10 |
| mpc_obs, scan points | 8/10 | 3/10 | 0/10 | 0/10 | 6/10 | 0/10 | 0/10 | 2/10 |

- **Time trial:** 10/10 on all four tracks (plain `mpc` 9/10 on map_test), at the same pace.
- **Compute:** 0.37 ms per tick at p50 (plain 0.13 ms), 0.55 ms p99.

### Reading the `mpc_obs` results
- **Static obstacles mostly solved** on three of four tracks: 0/40 → 28/40. Montreal remains at 1/10, like MPPI there (STAGE2.md §7).
- **Against slow opponents it is only a partial fix.** It passes on f (8/10 at k = 0.5) but rear-ends on the downloaded tracks. A moving obstacle's half-plane, propagated at constant velocity over 0.8 s, is often too late against a car braking for a corner. The 8 m detection range also gives little warning at 8 m/s.
- **The oracle does not help it**, and the scan-point source is clearly worse. Single nearest points per stage give inconsistent half-planes, and walls appear as obstacles twice (also through the track constraints).

## 4. Learned policies

**Tracks.** Training: 14 `f1tenth_racetracks` tracks (Austin, BrandsHatch, Budapest, Catalunya, Hockenheim, Melbourne, Monza, MoscowRaceway, Nuerburgring, Sakhir, Sepang, Shanghai, Silverstone, Sochi). Held out:
- 7 `f1tenth_racetracks` tracks: Oschersleben, Montreal, Spielberg, Zandvoort, SaoPaulo, YasMarina, Spa;
- the stack's own maps f and map_test, which are built differently: 0.05 m and 0.015 m cells, narrower corridors.

Three training tracks (Austin, Monza, Sochi) are also evaluated, to show the train/held-out gap.

**Python environment.** `zoo/learn/.env`, created with conda (miniforge) and a fresh Python 3.11. Packages from PyPI only: torch 2.15.0 (BSD-3-Clause), onnx 1.23.2 (Apache-2.0), numpy 2.4.6 (BSD-3-Clause).
- **The CPU-only torch wheel is not on PyPI**, so the PyPI wheel (a CUDA build) was used, with `CUDA_VISIBLE_DEVICES=""`. No GPU was present or used.
- No other downloaded code was run.
- Training ran CPU only, at most 8 threads, under `nice`.
- `zoo/learn/.env` (5.6 GB) and `zoo/learn/data` (276 MB) are git-ignored.

**Rust inference.** New crate `unicorn-zoo-learn`, using `tract-onnx` 0.23.10 (**MIT OR Apache-2.0**) with `default-features = false`.
- **tract matches PyTorch.** A seeded fixture (`zoo/learn/make_test_fixture.py` → `crates/unicorn-zoo-learn/tests/data`) checks that tract's output equals PyTorch's to within 1e-5 for both architectures.
- **Feature unification (`cargo tree -e features`):** adding tract only turns on `std`, `alloc`, `i128`, `derive` and `extra-traits` features on shared crates (bitflags, either, libc, num-traits, serde, zerocopy, syn). None changes numerics. The full workspace suite, including race's pinned hashes, passes with tract in the build.

### (a) TinyLidarNet-style 1D CNN, imitation from MAP

**Model.** The architecture of M. Zarrar, Q. Weng, B. Yerjan, A. Soyyigit, H. Yun, "TinyLidarNet: 2D LiDAR-based End-to-End Deep Learning Model for F1TENTH Autonomous Racing", IROS 2024 (arXiv 2410.07447), reimplemented from the paper because the authors' code has no license:
- Conv1d 24/36/48/64/64 filters, kernels 10/8/4/3/3, strides 4/4/2/1/1;
- FC 100/50/10;
- 2 tanh outputs: steer / s_max, and speed over [0, 8] m/s.
- Input: 1080 angular bins (centre beam) / 10 m.

**Data** (`collect_il`). MAP drove the training tracks along the centreline with its speed profile: 3 seeded random starts per track, 1 lap each.
- Gaussian noise (σ 0.05 rad) was added to the *applied* steering while the expert's clean command was recorded, following DART (Laskey et al., CoRL 2017), so the data includes recovery.
- 133,196 samples, doubled by mirroring the scan and negating the steering.

**Training.** MSE, Adam 5e-4, 25 epochs, batch 256, 10 % validation. Validation MSE 0.0020, in 264 s on 8 CPU threads.

### (b) PPO MLP

**Algorithm.** PPO (Schulman et al. 2017) with GAE (Schulman et al. 2016), written from the papers.
- 2×128 tanh MLPs for mean and value, state-independent log std.
- 7 environments × 512 steps per update, 10 epochs, minibatch 512, lr 3e-4, γ 0.99, λ 0.95, clip 0.2.
- Exported as the mean network, clamped to [-1, 1].

**Environment** (`rl_env`, a Rust example over stdin/stdout). The bench's simulator at 1080 beams, 25 Hz.
- Observation: 108 min-pooled bins / 10 m, speed / 8, last steer / s_max. This is the same binning function the Rust policy uses.
- Action: steer = a0·s_max, speed = 1–8 m/s.
- Reward: progress along the centreline in metres, −0.05·|Δsteer|, −10 for a crash, +10 for a lap.
- An episode ends on a crash, a lap, a stall (< 1 m in 5 s) or 120 s.

**Training.** 5.07M steps in 32.5 min of wall time.
- The 100-episode lap rate of the stochastic policy rose to 0.55–0.60 by 2M steps and stayed flat to 5M.
- **I stopped it there by hand**, per the instruction not to tune endlessly.
- The best checkpoint (lap rate 0.80 at 4.2M steps) is `ppo_best.onnx`. The curve is in `results/zoo/stage3/learn/ppo/{train.log, ppo_train_summary.json}`.

### Evaluation (seeds 0–9, time trial; `results/zoo/stage3/learn_eval/`)

| driver | train tracks (3) | lap / MAP | held-out f1tenth (7) | lap / MAP | f + map_test | static obstacles (all 12 tracks) |
|---|---|---|---|---|---|---|
| map (expert) | 30/30 | 1.00 | 70/70 | 1.00 | 20/20 | 0/120 |
| mppi_st | 30/30 | 1.29 | 70/70 | 1.30 | 20/20 | 118/120 |
| disparity | 30/30 | 2.24 | 65/70 | 2.07 | 10/20 | 108/120 |
| **tinylidarnet** | 30/30 | 1.00 | **70/70** | **1.00** | **20/20** | 11/120 |
| **ppo** | 25/30 | **0.82** | 68/70 | **0.79** | 4/20 | 6/120 |

- **Per-tick compute:** TinyLidarNet 60 µs p50 (94 µs p99), PPO 6 µs.
- **Steering-rate RMS:** TinyLidarNet 0.37 rad/s, PPO 1.0, MAP 0.89.

### Reading the learned-policy results
- **TinyLidarNet generalises.**
  - It reproduces its expert on every held-out f1tenth track (70/70) at the expert's pace, and drives smoother than it.
  - It also transfers to the stack's maps f and map_test (20/20), which differ in resolution, width and wall look. On f it laps 19.66 s against MAP's 18.85 s, because it imitates the centreline expert, not f's raceline.
  - It has never seen an obstacle and hits them: 11/120 on the static scenario.
- **PPO is faster than every other driver on the f1tenth tracks.** It laps at about 0.8× MAP's time and completes 68/70 held-out runs, but it fails on f and map_test (4/20). It is fast because it learned to use the simulator's grip.
  - **Its lap times are physically real in this sim:** a trace on f shows 8 m/s, its speed cap, held through every corner without a crash.
  - **This is a simulator exploit.** The f110_gym single-track model with μ 1.05 allows far more cornering than the stack's raceline is planned for (lateral 4.5 m/s², the real-car envelope). The robustness sweep confirms it: PPO collapses at μ 0.7.
  - **Read PPO's lap times as "what this sim permits"**, not as a racing result.
  - map_test's 1.2 m corridor and f's tight hairpins are out of its training distribution; the training tracks are 2.2 m wide everywhere.
- **Neither learned policy handles obstacles or opponents.** Nothing in their training data or reward contains them.

## 5. The full stack on downloaded tracks

**Pipeline** (`zoo/make_stack_maps.sh`):
1. Copy a track's png and yaml from the GPL f1tenth cache into `zoo/cache/stack_maps/<Name>/` (untracked).
2. Run `unicorn-globalplan --sim` to produce `global_waypoints.json`.
3. Write default sector files shaped like map f's (`default_sectors` example): two speed sectors at scaling 1.0, two OT sectors with `ot_flag: false`, split at half the raceline.

Bench tracks are named `gen:<Name>`.

**Generation results:**

| Track | Result |
|---|---|
| **IMS** | **Usable.** Line matches the circuit (290.9 m vs a 292.7 m centreline); 57.5 s to generate |
| **Hockenheim** | **Usable.** 353.7 m vs 359.4 m; 126 s |
| Montreal | Failed: "constraints are inconsistent", the IQP was infeasible |
| Oschersleben, Spielberg, Zandvoort, BrandsHatch | Generated, but 6–20 % shorter than the circuit and offset by up to 20 m. The map skeleton found shortcuts through free space between track sections. Points stay in free space, but they are not the circuit, so I did not use them |

Curvature and acceleration-limit warnings from globalplan appear on most tracks. The generated lines reach 15 m/s, against map f's 8.7: the stack's SIM vehicle config allows it, and these tracks have long straights.

**Results at shipped scaling 1.0** (`results/zoo/stage3/gen_tracks/`, seeds 0–9; done · crashes wall/car/obstacle):

| driver | IMS tt | Hockenheim tt | IMS static | Hockenheim static | IMS k0.5 | Hockenheim k0.5 | IMS k0.9 | Hockenheim k0.9 |
|---|---|---|---|---|---|---|---|---|
| unicorn | 1 · w9 | 8 · w2 | 0 · w10 | 5 · w4 t1 | 10 | 9 · w1 | 0 · w10 | 1 · w9 |
| unicorn recommended | 0 · w10 | 6 · w4 | 0 · w10 | 4 · w5 t1 | 9 · w1 | 8 · w2 | 0 · w10 | 0 · w10 |
| unicorn OT all | 1 · w9 | 8 · w2 | 0 · w10 | 5 · w4 t1 | 3 · w6/c1 (P1.1) | 3 · w6/c1 (P1.7) | 0 · w10 | 0 · w10 |
| map | 0 · w10 | 6 · w4 | 0 | 0 | 0 | 0 | 0 | 0 |
| mpc | 5 · w5 | 7 · w3 | 0 | 0 | 0 | 0 | 1 | 0 |
| mpc_obs | 5 · w5 | 8 · w2 | 1 | 4 | 2 | 7 | 2 | 1 |
| mppi_st | 0 · w10 | 0 · w10 | 0 | 0 | 0 | 0 | 0 | 0 |

**Results at speed scaling 0.7** (stack `sector_scaling` 0.7, a new driver parameter; zoo trackers `plan_speed_scale` 0.7; `results/zoo/stage3/gen_tracks_scaled/`):

| driver | IMS tt | Hockenheim tt | IMS static | Hockenheim static | IMS k0.5 | Hockenheim k0.5 |
|---|---|---|---|---|---|---|
| **unicorn** | **10/10** | **10/10** | **10/10** | 9/10 t1 | **10/10** | **10/10** |
| map | 7/10 | 9/10 | 0/10 | 0/10 | 0/10 | 0/10 |
| mpc_obs | 9/10 | 10/10 | 5/10 | 10/10 | 8/10 | 4/10 |
| mppi_st | 10/10 | 10/10 | 10/10 | 9/10 | 7/10 | 5/10 |

### Reading the generated-track results
- **The stack runs on downloaded tracks** once they have a globalplan raceline and default sectors.
- **At full generated speed (up to 15 m/s) every driver crashes often.** This includes the stack (1/10 on IMS) and mppi_st (0/20).
- **IMS is especially hard:** its raceline runs 0.5 m from a thin pit wall along the main straight, and a car starting from a centreline offset hits it.
- **At 0.7 scaling the stack is the most reliable driver there:** 10/10 time trial on both tracks, 19/20 static, and 20/20 against the k = 0.5 opponent with no contact. So the full-scale failures are the generated speed profile, not the maps or the stack's wiring.
- **The recommended fixes are slightly worse at full speed** (e.g. IMS k0.5 9/10 vs 10/10), within n = 10 noise.
- **OT sectors on:** the stack passes the k = 0.5 opponent (P1.1 and P1.7 per run) but hits the wall in 6 of 10 runs. This is the same pattern as map_test in stage 2.
- **Behind a k = 0.9 opponent at full speed the stack hits the wall in 19 of 20 runs.** I did not investigate further.

## 6. Failures and caveats

1. **PPO exploits the simulator's grip.** Its lap times do not transfer, it collapses at μ ≤ 0.7, and it fails on the stack's maps. I stopped training at a flat lap rate rather than tune further.
2. **Neither learned policy handles obstacles** (TinyLidarNet 11/120, PPO 6/120 on static boxes).
3. **`mpc_obs` handles static boxes but not slow opponents**, except on f.
4. **Sim scan noise is a collision-model artefact** in `unicorn-sim`/`f110_gym`. Only the observation-noise columns measure drivers.
5. **Globalplan failed or took shortcuts on 5 of 7 tried tracks.** On the 2 good ones the full-speed profile is too fast for every driver.
6. **The stack is sensitive to scan noise through ABD+KF** (5/10 at 0.10 m on the driver's scan).
7. **MPPI at 25 Hz** loses half its runs.
8. **Stage-1 MPPI numbers have a 1-ulp sensitivity** (§1).

## 7. Files

### New crate `crates/unicorn-zoo-learn/`
- `src/lib.rs`: the ONNX policy, binning, and registry for `tinylidarnet` and `ppo`.
- `tests/parity.rs` and `tests/data/{cnn,mlp}.onnx, parity.json`: tract vs PyTorch.

### `unicorn-zoo`
- `mpc.rs`: track and obstacle half-planes, `mpc_obs` (registry), 2 new tests.

### `unicorn-zoo-stack`
- `sector_scaling` parameter and `scale_sectors`, with a test.
- `examples/default_sectors.rs`.

### `unicorn-bench`
- `gen:<Name>` tracks (`load_stack_dir`).
- New options: `--mu`, `--cmd-delay-ms`, `--obs-noise`.
- Learned drivers through `build_all`.
- Examples `collect_il.rs` and `rl_env.rs`; `trace_episode` accepts `gen:` maps.

### Scripts
- `zoo/make_stack_maps.sh`, `zoo/run_stage3.sh`, `zoo/robust_table.py`
- `zoo/learn/{collect.sh, envclient.py, train_tinylidarnet.py, ppo.py, make_test_fixture.py, .gitignore}`

### Results
- `results/zoo/stage3/`:
  - `robust/` (11 conditions)
  - `mpc_obs/`
  - `tuning_mpc_obs*/`
  - `learn/` (models and training logs)
  - `learn_eval/`
  - `gen_tracks/`
  - `gen_tracks_scaled/`
- `results/zoo/stage1/` (rerun) and `results/zoo/stage1_old_build/`.

### Docs
- `docs/zoo/STAGE3.md`, and STAGE1.md §4 (rerun note and tables).

