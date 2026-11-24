# unicorn-prediction

Port of `prediction/gp_traj_predictor`.

## 1. Ported

Launched by `race.launch.xml` (lines 104-106): `opponent_trajectory`, `gaussian_process_opp_traj` (pinned
with `taskset -c 1`) and `opp_prediction`. Not launched: `predictor_opponent_trajectory` and
`dynamic_prediction_server`; no launch or yaml file in the stack refers to either.

| Original (`src/`) | Lines | Launched | Rust module |
|---|---|---|---|
| `opponent_trajectory.py` | 509 | yes | `opponent_trajectory.rs` (`OpponentTrajectoryNode`) |
| `gaussian_process_opp_traj.py` | 475 | yes | `gaussian_process_opp_traj.rs` (`GpOppTrajNode`) |
| sklearn `GaussianProcessRegressor`, kernels | n/a | yes | `gp.rs` |
| scipy `fmin_l_bfgs_b` (`__lbfgsb.c`) | n/a | yes | `lbfgsb.rs` |
| `ccma` package, ForzaETH fork (external) | n/a | yes | `ccma.rs`, 2D, Pascal kernel, padding mode only |
| `np.interp` | n/a | yes | `interp.rs` |
| `opp_prediction.py` | 515 | yes | `opp_prediction.rs` (`OppTrajPredictor`) |
| `predictor_opponent_trajectory.py` | 273 | no | `predictor_opponent_trajectory.rs` (`PredictorNode`) |

`ObstacleArray` is defined in this crate's `lib.rs` because `unicorn_core::msgs` lacks it; it could
move to `unicorn-core`. `np_interp` could move too. nalgebra was not needed: `gp.rs` has its own safe
Cholesky over reusable buffers. There is no `unsafe`.

The optimizer follows `__lbfgsb.c` statement by statement, with one exception: the subspace system
that scipy solves through `formk` is solved here with a dense Cholesky of the reduced Hessian (n = 4).
I read scipy's source at v1.17.0, because the v1.18.1 path was not fetchable. The baseline runs scipy
1.18.1; agreement with it is measured below.

## 2. Not ported

- `prediction_node.py` (39 lines): rclpy helper, ROS only.
- `dynamic_prediction_server.py` (36 lines): declares parameters and does nothing else; not launched.
- Markers in the crate, including `opp_prediction`'s `frenet2glob` service calls, which only markers use.
  The nodes publish simplified markers (section 7).
- CCMA's other kernels and modes, which the stack does not use.
- Waypoints arriving after startup. The Python keeps `self.track_length` live while its waypoint lists
  stay fixed; the Rust nodes take the first message only. A node must rebuild the struct to change map.
- `opp_prediction`'s unused members: Stanley gains, `max_v`, `cx`/`cy`, `state`.

## 3. Verification

**CCMA.** After the first lap, `d_m` in `/opponent_trajectory` comes from the `ccma` package. The stack
installs `git+https://github.com/ForzaETH/CCMA.git` without pinning a commit. `ccma.rs` ports that fork, and
the baseline runs an unmodified copy at commit 6b8a80e from `baseline/vendor`. The port matches it within
1e-9 on 5 curves, and the pipeline comparison below runs the real package on the Python side and the port on
the Rust side. A car may run a different commit of the fork. This fork adds no input noise.

**The original does not use random restarts.** It passes a custom optimizer that calls `fmin_l_bfgs_b`
once, with `n_restarts_optimizer` left at 0, and sklearn clones the kernel on each fit. A fit is therefore
one deterministic run from the same starting hyperparameters, which allowed comparing optimizer paths and
not only the likelihood reached.

`baseline/gen_unicorn_prediction_fixtures.py` runs the original nodes with ROS stubbed, and
`tests/golden.rs` compares. Regenerate with `--ccma-dir baseline/vendor`. Test status: 10 passed, 0 failed, plus
2 unit tests. `cargo clippy` is clean for this crate and `cargo fmt` has been applied.

**L-BFGS-B against scipy** (Rosenbrock, a non-convex function and a linear function; 7 runs with active,
fixed and violated bounds). Same iteration and evaluation counts in all 7. Worst difference in any
evaluated point: 2.6e-11.

**GP against sklearn 1.9.0**, on 15 hand-made datasets (lap, half lap, partial lap, 1, 2 and 10 points,
constant and zero y, duplicate x with same and different y, all x equal, finish-line wrap, scaled y,
tiny spacing) plus samples of the real pipeline fits, each with both kernels:

| Comparison | Tolerance enforced | Worst measured |
|---|---|---|
| Fixed hyperparameters: posterior mean | 1e-7 | 3.4e-10 |
| Fixed hyperparameters: posterior std | 1e-7 | 2.4e-10 |
| Fixed hyperparameters: lml, relative, thetas include the bounds | 1e-5 | 1.1e-6 |
| Fixed hyperparameters: gradient, relative | 1e-6 | 9.8e-8 |
| Fitted: lml reached, 82 of 86 fits | 1e-6 | 6.5e-8 |
| Fitted: posterior mean, same 82 fits | 1e-4, or twice sklearn's own spread if larger | 6.5e-5 |
| Fitted: posterior std, same 82 fits | 1e-4, or twice sklearn's own spread if larger | 1.3e-5 |

Fitted `theta` can differ by up to 5.2 in these 82 fits, because `C2` and `noise` are redundant (their
product is all that matters) and the likelihood is flat along that direction. Evaluation counts
differ in 12 of them.

**The other 4 of 86 fits differ, and sklearn does not reproduce itself on them either.** Numbers are for the
current fixtures:

| Fit | Rust vs the stored sklearn run | sklearn alone, 60 runs with 1e-13 relative noise on `y` |
|---|---|---|
| `pipeline_fit_54/rbf`, n=241 | lml -462.42 vs -142.44, mean up to 16.5 m/s apart | Reaches both -142.438 and -462.421 |
| `duplicates_same_y/matern` | lml 1.6e-4, mean 0.13 | lml spread 9.7e-4 |
| `constant_y/rbf`, `/matern` | lml 8e-6, 4e-6; mean under 1e-12 | lml spread 1.4e-4, 5.1e-5 |

The mechanism, traced for `pipeline_fit_54/rbf`: at evaluation 4 the line search lands on a numerically
singular covariance, where f is about 5e12 and the Rust and sklearn values differ by 7%. That noise sets the next
trial point, and the path separates at evaluation 5 (the `trace` output of `gp_matches_sklearn`).

**How the test decides.** `baseline/gp_blas_sensitivity.py --noise-test`, which the fixture generator runs, fits
every fixture fit 60 times with sklearn, each with fresh 1e-13 relative noise on `y`, and writes
`prediction_gp_unstable.json`. A fit is unstable if those runs differ by more than 1e-6 in lml. `judge` in
`tests/golden.rs` then applies these rules, with no allowance for a number of fits:

- A fit matches if lml is within 1e-6 of the stored run and the posterior is within the limits in the table.
- A fit that differs and is stable **fails**.
- A fit that differs and is unstable passes only if lml is within 1e-3 of one of sklearn's own optima **and** the
  posterior matches that optimum's. Otherwise it fails.

This replaces the earlier rule, which excused any difference after a singular evaluation or a spread across OpenBLAS
kernels, up to 6 fits. The pipeline test uses the same data for its `vs` fits, in place of its allowance for the
`sparse_fast` scenario, checking lml only since it has no posterior per fit.

**Evidence that it works:**

- It is robust to regeneration: fixtures regenerated with `OPENBLAS_CORETYPE=HASWELL` and again with the default
  kernel both passed. The accepted set changed between them, as expected: `duplicates_same_y/matern` under the
  default, `pipeline_fit_53/rbf` under Haswell. Sklearn found 9 and 10 unstable fits of 159 respectively.
- It still catches real divergence: with the optimizer's `factr` temporarily changed from 1e7 to 1e11, the test failed
  on its first fit (`lap_vs/rbf`: "sklearn is stable here", lml off by 6.9e-5, sklearn's mean spread 1.8e-12).
  `judge_rejects_real_divergence` also checks each rejection rule on synthetic input.

**Limits of this test.** A rare optimum can be missed: one reached 1 time in 10 is missed by 60 runs with probability
0.2%, and then the test fails with a message rather than passing wrongly. The mean tolerance grows with sklearn's own
spread, so on a fit like `duplicates_same_y/matern` (spread 0.18) it says little. A multi-threaded BLAS regeneration
was not completed. Regenerating now takes several minutes, with `NOISE_TEST_WORKERS` setting the process count. The
OpenBLAS-kernel comparison remains available by running the script without arguments, and no test reads it.

**Whole pipeline** (collector, then GP node, feeding back), on 10 scenarios driven around map `f` at
varying `d` with seeded noise: nominal, a first half lap across the finish line, dropouts, repeated
short gaps, off-trajectory excursions with OVERTAKE and a late reply, dirty data (speed spikes, s jumps,
static and second obstacles, frozen stamps, off-track `d`), a fast opponent, sparse visibility, a
partial lap and a too-distant opponent. Every published message is compared.

| Output | Tolerance enforced | Worst measured |
|---|---|---|
| Message counts, lap counts, flags, source message | exact (lap counts 1e-12) | equal |
| `/proj_opponent_trajectory` s, d, time | 1e-12 | within tolerance |
| `/proj_opponent_trajectory` vs, vd | 1e-9 | within tolerance |
| Trajectory x, y, d, vd, d_var | 1e-3 | 8.0e-12 |
| Trajectory vs, vs_var | 1e-2 | 1.3e-6 |
| Fit lml, per update | 1e-6 | 2.2e-8 |

One update of the 57 has its `vs` excluded in the current fixtures: `sparse_fast` message 2, where the stored sklearn
run and the port are on different optima (310 apart in lml), both of which sklearn reaches under noise.

**`opp_prediction`**: 38 scripted ticks of the original `loop()`: on and off the trajectory, out of range,
expiry, wrap, lap below 1, static-only, and changed parameters. Published topic order is exact and
values are within 1e-9. **`predictor_opponent_trajectory`**: 4 cases, including across the finish line,
worst 2.8e-10. **`np.interp`**: 5 cases including unsorted `xp`, within 1e-13.

**Line coverage of the original under these fixtures:** 342/364 in `opponent_trajectory.py`, 312/323 in
`gaussian_process_opp_traj.py`, 359/383 in `opp_prediction.py`. Logic lines not reached, so **unverified**:
`opponent_trajectory.py` 293-299 (appears unreachable: `start_index` cannot empty the list) and 425 (wrap
with no detections), and `gaussian_process_opp_traj.py` 106, 121 (empty prediction grid). The rest is
markers, process startup, or dead code.

**Unverified:**

- Failure parity: no fixture made sklearn raise (cholesky failure), so `Err` paths are only tested for
  not panicking. Bad input such as NaN returns `Err` here where the Python process would die.
- Anything involving real ROS, real tracker data, or the car's CPU. The input is synthetic.
- Why the worst relative lml at fixed theta is 1.1e-6. I did not attribute it to a specific theta.

## 4. Measured improvements

Measured on this machine (AMD Ryzen 9 7950X), with the real CCMA on both sides. None of this was measured on
the car. Other jobs were loading the machine (load average 30 to 68), and my own docker builds overlapped the
first two Rust runs, so their upper values are inflated.

Same recorded data on both sides, single core, three alternating process runs (spread shown as low to high
across runs). Python used one BLAS thread under `taskset`, confirmed with threadpoolctl.

```
taskset -c 1 baseline/.env/bin/python baseline/bench_unicorn_prediction.py 10
CARGO_TARGET_DIR=target/unicorn-prediction cargo build --release -p unicorn-prediction --example gp_bench
taskset -c 1 target/unicorn-prediction/release/examples/gp_bench 10
```

**Time per GP update** (`get_opponnent_wpnts`, the 8 updates of the nominal run, 10 repeats). Markers and ROS
are excluded on both sides.

| | Python p50 (ms) | Rust p50 (ms) | Python mean (ms) | Rust mean (ms) | Python max (ms) | Rust max (ms) |
|---|---|---|---|---|---|---|
| Half lap (n = 136 to 306, vs and d) | 246 - 266 | 62 - 143 | 264 - 291 | 62 - 99 | 499 - 757 | 112 - 244 |
| Whole lap (n about 410, vs and CCMA) | 365 - 397 | 122 - 167 | 391 - 420 | 142 - 226 | 462 - 903 | 270 - 767 |
| Every update | 365 - 397 | 118 - 157 | 359 - 388 | 122 - 194 | 499 - 903 | 270 - 767 |

So Rust is about 2.3 to 3.4 times faster per update on median, with the same result apart from the
rounding-dependent fits in section 3. Updates arrive about once per half lap (roughly 11 s here), so 0.4 s was
not close to a deadline in either version; the gain is less CPU on the pinned core and less latency, not a
missed deadline fixed.

**Parts, on the real whole-lap data (n=411, predicting 838 points; CCMA on the 387-point path of that update):**

| | Python p50 (ms) | Rust p50 (ms) |
|---|---|---|
| Fit, RBF | 296 - 323 | 106 - 187 |
| Fit, Matern | 284 - 315 | 104 - 133 |
| One lml and gradient | 15.2 - 21.1 | 5.6 - 7.5 |
| CCMA filter | 22.2 - 27.6 | 0.038 - 0.047 |
| Predict with std, RBF | **9.5 - 11.1** | **13.4 - 21.8** |
| Predict with std, Matern | 13.2 - 15.2 | 13.1 - 16.8 |

**Where Rust is not better:** RBF predict is slower than Python, and Matern predict is about even, since
OpenBLAS's AVX-512 solves beat this code's portable build at that size. The advantage also shrinks as n grows,
and is gone by n=800:

| Fit, RBF, subsampled lap | n=50 | n=100 | n=200 | n=400 | n=800 |
|---|---|---|---|---|---|
| Python p50 (ms) | 6.3 - 11.1 | 20 - 25 | 35 - 42 | 285 - 324 | 1021 - 1099 |
| Rust p50 (ms) | 0.37 - 0.43 | 4.0 - 4.9 | 13.7 - 16.3 | 88 - 133 | 984 - 1259 |

Real lap data stays near n=410 on this map, because pruning keeps one point per two waypoints. One earlier run
with `RUSTFLAGS="-C target-cpu=native"`, before CCMA was replaced, gave about 87 ms per update at p50, 65 ms for
n=400 and 716 ms for n=800; that build would not be portable to the car, and the car's CPU is unmeasured.

**`opp_prediction` tick** (200 steps; no ROS publishing; Python's `frenet2glob` stubbed to return at once):

| | Python p50 (ms) | Rust p50 (ms) |
|---|---|---|
| On trajectory | 1.9 - 2.7 | 0.147 - 0.150 |
| Off trajectory | 1.5 - 1.9 | 0.002 - 0.003 |

The real off-trajectory Python tick also makes 200 blocking service calls (bug 8), which are removed here and are
not included in the figure above. I did not measure their cost.

## 5. Bugs found in the original

Preserved unless stated. Paths are under `prediction/gp_traj_predictor/src/`. All are from reading the
code; where a fixture confirms one, that is stated.

1. `gaussian_process_opp_traj.py:364,398`: on whole laps `vs_pred` is trimmed of the wrap padding but
   `sigma_vs` is not, so `vs_var[j]` belongs to a waypoint about 3 m (roughly 30 waypoints) earlier.
2. `gaussian_process_opp_traj.py` optimizer, seen in `sparse_fast`: the first L-BFGS step uses the full
   gradient and is not scaled, because all variables are boxed. It can jump `length_scale` to its 1e5
   bound (seen at evaluation 1 of the traced fits), and fits can stay there or in a poor optimum. Input: an opponent at twice raceline speed.
   Outputs a constant speed profile of 8.05 m/s over the whole lap (n=257, 263), or a peak of 26.6 m/s
   for an opponent whose raw `vs` is about 13 m/s (n=241). The fit also depends on rounding, as in
   Verification. **Worth your decision**, as it feeds the planner's prediction.
3. `gaussian_process_opp_traj.py:191-205`: pruning at `lap_count >= 1` keeps only bins below `last_s`
   and `track_length`, so the last bin is lost, and on the half lap at `lap_count == 1` every detection
   past the finish line (`s + L`) is lost. Seen in `nominal`: the second half lap fits n=136 where the
   first fits n=306.
4. `gaussian_process_opp_traj.py:142`: at `lap_count == 1` the current half lap is appended a second time
   (the same objects). Below 200 points these exact duplicates survive into the fit.
5. `gaussian_process_opp_traj.py:148`: the second publish re-sends the earlier message object, so its
   `lap_count` is 1.0 rather than 1.1, with the list updated in place.
6. `opponent_trajectory.py:220`: after publishing off-trajectory, it waits up to 3 s for a new trajectory,
   which only the **unlaunched** `predictor_opponent_trajectory` would send, since the GP node ignores
   these messages (`gaussian_process_opp_traj.py:91`). So with the launched set each event waits the
   full 3 s, with no on-trajectory check. The `off_trajectory` scenario publishes 8 such messages; it also
   injects one reply to exercise the early exit. The off-trajectory prediction never runs.
7. `opponent_trajectory.py:319`: `rate.sleep()` is only reached when an opponent is seen, so with no
   dynamic obstacle the loop spins without sleeping. A timer-driven node avoids this (**fixed by
   structure**; output is unaffected). CPU use not measured.
8. `opp_prediction.py:375,463`: one blocking `frenet2glob` service call per predicted step, for markers
   only. **Removed** with the markers, which does not change published predictions.
9. `opponent_trajectory.py:146`: on a time gap, `lap_count` grows by the last step's `trav_dist` rather
   than the distance covered. Seen in `dropouts`: lap counts become 1.502, 2.002, and so on.
10. `opponent_trajectory.py:193`: after a gap sets `first_point`, the next accepted point pops the
    **oldest** detection, not the new one.
11. `gaussian_process_opp_traj.py:395,398`: `d_var` and `vs_var` hold standard deviations, not variances.
12. `opp_prediction.py` parameter `speed_offset` is declared and never used; the README's
    `update_waypoints` is not declared on this node at all.
13. The stack's install scripts do not pin the `ccma` fork, so a car may run a different commit.

Crashes, **fixed** because they would otherwise panic or stop the Rust node. Results for valid input
are unchanged:

- `opp_prediction.py:342` `ZeroDivisionError` at `n_time_steps == 1`: uses `w = 0`. Line 482 `NameError` at
  `n_time_steps == 0`: publishes empty lists.
- `opp_prediction.py:321` `AttributeError` if an obstacle arrives before `/centerline_waypoints`, which the
  node does not wait for: `step` does nothing until `ready()`.
- `opp_prediction.py:191` `IndexError` on an empty trajectory: the message is ignored.
- `opponent_trajectory.py:363` `AttributeError` if all trajectories so far arrived during OVERTAKE: the check
  is skipped.
- `gaussian_process_opp_traj.py:107,113` `NameError` if the first half lap found no grid, and sklearn or
  `IndexError` failures on empty or NaN data: `Err`, and the node can continue.
- `predictor_opponent_trajectory.py:184` sklearn `ValueError` on an empty grid: `Err`.

## 6. Follow-ups for the ROS 2 node layer

All topics use the default QoS with depth 10 in the original. Header stamps are not modeled; set them when
publishing, with `frame_id` `opponent_trajectory` on trajectories and `map` on predictions.

**`OpponentHalflap` (`OpponentTrajectoryNode`)**

- Startup: wait for the first `/global_waypoints` (`WpntArray`), then construct. The original also waits for
  the first `/tracking/obstacles`.
- Subscribes: `/tracking/obstacles` (`ObstacleArray`, `on_obstacles`, with `stamp = sec + nanosec * 1e-9`),
  `/car_state/odom_frenet` (`Odometry`: pose.x, pose.y, twist.x, twist.y to `on_odom_frenet`),
  `/opponent_trajectory` (`on_opponent_trajectory`), `/state_machine` (`String`, `on_state_machine`).
- Publishes: `/proj_opponent_trajectory` (`ProjOppTraj`), each message returned by `step`.
- Parameters: `loop_rate` 25, `max_opponent_distance` 30.0.
- Timer: call `step(now)` at `period()`, which is 25 Hz, or 50 Hz during the wait loop. `now` must be on the
  same clock as the obstacle stamps.

**`GP_trajectory` (`GpOppTrajNode`)**

- Startup: wait for the first `/global_waypoints`, then construct.
- Subscribes: `/proj_opponent_trajectory`, calling `on_proj_opp_traj`.
- Publishes: `/opponent_trajectory`, each returned message, in order (0 to 2 per input).
- **Threading:** see section 7. The original's `wait_for_message` creates a new subscription per message, so
  anything published during a fit is dropped; the node keeps that.
- Pinning: the launch file uses `taskset -c 1`; keep that in the launch prefix or set affinity.

**`opponent_propagation_predictor` (`OppTrajPredictor`)**

- Startup waits in the original: `/global_waypoints`, `/global_waypoints_scaled`, `/global_waypoints_updated`,
  `/opponent_trajectory`, `/tracking/obstacles`. The Rust struct only needs `ready()` to be true.
- Subscribes: `/tracking/obstacles`, `/car_state/odom_frenet` (pose.x), `/opponent_trajectory`,
  `/global_waypoints_updated`, `/centerline_waypoints`. `/state_machine` is stored by the original but unused.
- Publishes, in this order per tick from `StepOutput`: `/opponent_prediction/force_trailing` (`Bool`, if set);
  `/opponent_prediction/obstacles` and `/opponent_prediction/obstacles_pred` (if `obstacles_published`);
  `/opponent_prediction/obstacles_pred` (always); empty `/opponent_prediction/obstacles` (if `delete_all`).
- Service: `/init_opp_trajectory` (`SetBool`). On `true`, publish `init_opp_trajectory()` on
  `/opponent_trajectory`.
- Parameters, runtime-settable: `n_time_steps` 200, `dt` 0.02, `save_distance_front` 6.0,
  `max_expire_counter` 10, `speed_offset` 0 (unused). Assign `params` to change them.
- Timer: 10 Hz. The original sleeps 0.1 s after its work, so it runs a little slower than that.
- Consumers of its output: `dynamic_avoidance_node`, `change_avoidance_node`, `sqp_avoidance_node`,
  `state_machine_node`.

**Not launched:** `PredictorNode` subscribes to `/opponent_trajectory` and `/proj_opponent_trajectory`, and
publishes `/opponent_trajectory`. Launching it would change bug 6's behaviour, so that is your decision.

## 7. ROS 2 nodes

All in `ros/src/bin/`, with shared conversions in `unicorn_nodes::prediction` at the end of `ros/src/lib.rs`. Every
topic uses reliable, volatile, depth 10, which is what the Python's `depth=10` means. Peers checked in source:
`/tracking/obstacles` is published with depth 5, `/global_waypoints_updated` with depth 10, both reliable and
volatile. `ros2 topic info -v /opponent_trajectory` confirmed reliable and volatile on all 8 endpoints.

| Executable (node name) | Source | Topics in | Topics out | Parameters |
|---|---|---|---|---|
| `opponent_trajectory` (`opponent_trajectory`, launched as `OpponentHalflap`) | `opponent_trajectory.rs` | `/global_waypoints`, `/tracking/obstacles`, `/car_state/odom_frenet`, `/opponent_trajectory`, `/state_machine` | `/proj_opponent_trajectory`, `/opponent_marker` | `loop_rate` 25, `max_opponent_distance` 30.0, `markers` |
| `gaussian_process_opp_traj` (launched as `GP_trajectory`) | `gaussian_process_opp_traj.rs` | `/global_waypoints`, `/proj_opponent_trajectory` | `/opponent_trajectory`, `/opponent_traj_markerarray` | `markers` |
| `opp_prediction` (`opponent_propagation_predictor`) | `opp_prediction.rs` | `/global_waypoints`, `/global_waypoints_scaled`, `/global_waypoints_updated`, `/centerline_waypoints`, `/opponent_trajectory`, `/tracking/obstacles`, `/car_state/odom_frenet`, `/state_machine` (unused, as in the original) | `/opponent_prediction/obstacles`, `/opponent_prediction/obstacles_pred`, `/opponent_prediction/force_trailing`, `/opponent_predict/beginn`, `/opponent_predict/end`, `/opponent_prediction_markerarray`; on the service, `/opponent_trajectory` and `/opponent_traj_markerarray`. Service server: `/init_opp_trajectory` (`std_srvs/SetBool`) | `n_time_steps` 200, `dt` 0.02, `save_distance_front` 6.0, `max_expire_counter` 10, `speed_offset` 0, settable at runtime; `markers` |
| `predictor_opponent_trajectory` (not launched) | `predictor_opponent_trajectory.rs` | `/global_waypoints`, `/opponent_trajectory`, `/proj_opponent_trajectory` | `/opponent_trajectory`, `/opponent_traj_markerarray` | `markers` |

**GP fitting.** The fit runs on a dedicated worker thread, so the executor keeps spinning. A rendezvous channel
hands a message over only while the worker is idle, and a message arriving during a fit is dropped with a warning.
That is the original's behaviour: its main loop subscribes only between fits, so it drops those messages too. The
difference is that the original's executor did not spin during a fit, so this is more responsive than the
original, not less. Measured in the smoke test: the parameter service answered in 0.6 to 5.7 ms during fits that
took 121 to 245 ms end to end. `predictor_opponent_trajectory` fits at most 30 points, so it fits in the callback.

**Smoke test** (docker, `ROS_DOMAIN_ID=15`, all four nodes, a scripted opponent on map `f` for 34 s, about 2 laps):

| Node | Confirmed |
|---|---|
| All | Survived empty waypoints, an empty trajectory and a NaN obstacle, then worked; waypoint rejection was logged. All 4 alive at the end. |
| `opponent_trajectory` | `ros2 topic echo --once` on `/proj_opponent_trajectory`: lapcount 0.5. 9 messages. `/opponent_marker` published. Parameters listed by `ros2 param list`. `loop_rate:=0` exits with a clear error. |
| `gaussian_process_opp_traj` | `ros2 topic echo --once` on `/opponent_trajectory`: lap_count 0.5. Trajectories of 777 waypoints, frame `opponent_trajectory`. In a burst of 5 messages, 4 were dropped and logged, and 1 was fitted (lap_count 5.0). One further trajectory in that window came from the collector's own time-gap message (lap_count 2.002), not from the burst. `markers:=false` gave trajectories and no markers. |
| `opp_prediction` | `ros2 topic echo --once` on `force_trailing`: True. 255 obstacle publishes, 510 prediction publishes (two per tick, as in the original). `ros2 param set n_time_steps 50` changed the obstacle list from 200 to 50 while running. `dt:=hello` exits with a clear error. |
| `predictor_opponent_trajectory` | During a -0.5 m excursion, 5 `/opponent_trajectory` messages carried its `vs_var == 69` mark. |

The smoke test checks that data flows; golden tests check values. It did not compare node output with the Python
nodes running live.

**Second smoke test** (docker, `ROS_DOMAIN_ID=15`, a scripted opponent at raceline speed, run once without and once
with `predictor_opponent_trajectory`, and all nodes started with one `--params-file`):

| Item | Confirmed |
|---|---|
| `/init_opp_trajectory` | `ros2 service call` with `data: true` returned `success=True`, `Feature turned ON`. One `/opponent_trajectory` followed: 777 waypoints, `lap_count` 0, empty `frame_id` as in the original, `proj_vs_mps` and `s_m` equal to the waypoints. One `/opponent_traj_markerarray` followed, and `force_trailing` was then True. With `data: false` it returned `Feature turned OFF` and published nothing. |
| `--params-file` | Node-name sections and a `/**` section. `n_time_steps` 30 and `dt` 0.03 changed the published obstacle count and prediction `dt`; `ros2 param get` returned the file's values, and a parameter absent from the file kept its default. The launch-renamed `OpponentHalflap` section applied. |
| OVERTAKE | With `/state_machine` at OVERTAKE, a trajectory shifted by 1 m gave 0 off-trajectory messages in 5 s, because it is not stored. The same shifted trajectory in GB_TRACK gave the first off-trajectory message 0.25 s later. |
| 3 s wait, no predictor | Off-trajectory messages 3.27 and 3.29 s apart: the 3 s wait plus the 6 points needed to trigger again. With the predictor running, its replies end the wait and they came 0.54 to 1.39 s apart. |

**Left out.** The `convert_*` service clients, since only markers used them.

**Marker simplifications, RViz only.** No node in the stack reads these as data. `/opponent_marker` is the newest
detection rather than a rolling set. `/opponent_traj_markerarray` and `/opponent_prediction_markerarray` are one
line each, without per-point height or width. `/opponent_predict/beginn` and `/end` sit at the first and last
predicted obstacle, which on the trajectory branch is one step past the original's begin point.

**Differences from the original, none of them in published predictions:**

- Inputs that arrive before the first valid `/global_waypoints` are not kept by the three nodes that build on it.
  The original's callbacks stored them. The publisher repeats every 2 s and the others are periodic, except that
  an `/opponent_trajectory` published that early would not count for `opponent_trajectory`.
- `opp_prediction` starts once all its inputs have been seen, in any order. The original waits for them in sequence.
- `opponent_trajectory` steps at its period even with no opponent, where the original spins (bug 7).
- A GP error logs at most once per second and the node continues, where the original's process dies.

**Not exercised:** the launch file and `taskset` prefix, simulated time, real tracker or planner peers, and
`cargo clippy` on `ros/src/bin` (not requested, and it would rebuild in the shared target; the release build shows
no warnings for these files).

## 8. Fixes

All flags default to false. With them off, the golden parity tests pass with no change to `tests/golden.rs` or the
fixtures. Each is also a ROS parameter of the same name, read at startup, and a wrong type exits with a clear error.

| Flag | Struct and how to set it | Node |
|---|---|---|
| `fix_gp_sanity` | `gaussian_process_opp_traj::Params`, passed to `GpOppTrajNode::with_params` | `gaussian_process_opp_traj` |
| `fix_gp_var_align` | same | same |
| `fix_gp_prune` | same | same |
| `fix_lap_count_gap` | `opponent_trajectory::Params`, passed to `OpponentTrajectoryNode::new` | `opponent_trajectory` |

| Flag | Defect | What changed | Test (`tests/fixes.rs`) | Measured, off then on | Known risk |
|---|---|---|---|---|---|
| `fix_gp_sanity` | Bug 2: `C1` starts at 0.5 with `y` near 8 m/s, and the first L-BFGS step lands on a bound. `gaussian_process_opp_traj.py:63-70,346` | Fits start from values scaled to the data. A fit whose prediction leaves the observed range by more than a quarter of that range, inside the data's span, is rejected. Earlier estimates stay; a waypoint with none gets the prediction limited to the observed range. | Recorded flat 8.05 m/s input: flat off, varied on. Recorded peak input: rejected, earlier values kept. Nominal run: nothing rejected. | Fits that change optimum under noise: 2 to 0 of 73. Flat profiles: 2 to 0. vs RMSE over all scenarios 0.975 to 0.841, **max error 12.57 to 18.58 m/s (worse) alone**. | See below. |
| `fix_gp_var_align` | Bug 1: `gaussian_process_opp_traj.py:364,398` | `sigma_vs` is trimmed with `vs_pred`. | A 6 m data gap centred at 33 m: the `vs_var` peak moves from more than 2 m off to within 0.5 m. | vs and d unchanged. | No node in the stack reads `vs_var` except for marker colour, so this has no effect on racing today. |
| `fix_gp_prune` | Bugs 3, 4: `gaussian_process_opp_traj.py:191-205,142` | The half-lap fit at `lap_count == 1` is not pruned. That half lap is not added twice. Every bin is kept, including the end of the track. | Three tests, one per defect, using half-lap inputs. | `nominal` second half-lap fit keeps its detections past the line (n=136 with the flag off). `nominal` vs RMSE 0.383 to 0.076, d RMSE 0.0104 to 0.0047. All scenarios: vs RMSE 0.975 to **0.998 (slightly worse alone, from `sparse_fast`)**, d RMSE 0.0634 to 0.0630. | More points in the fit at `lap_count == 1`, so that one update takes longer. Not timed. |
| `fix_lap_count_gap` | Bug 9, `opponent_trajectory.py:146`, and bug 10, `:193`. Clearly defects: see below. | A time gap adds the half lap's distance to `lap_count`, not the last step's. After a detection gap, the new point with unknown velocity is dropped, not the oldest detection. | A 1 s gap: `lap_count` grows by the distance covered. A 1.5 m jump: 1 sample at 0 m/s off, none on. | 0 m/s samples 21 to 0. `sparse_visibility` vs RMSE 0.547 to 0.133. All scenarios: vs RMSE 0.975 to 0.821. `dropouts` final lap count 3.002 to 3.245, for 3.6 laps driven. | `lap_count` still undercounts, since distance during a gap is unseen. Nothing reads its fraction. |

**Why `fix_lap_count_gap` is a defect, not a choice.** Line 193 drops the oldest detection and keeps the new point
whose `vs` is 0 because no velocity is known, which then enters the speed fit as a real 0 m/s sample at racing speed.
The zero samples alone produce the worst `sparse_visibility` errors. Line 146 is less important: only its effect on
the reported count changes.

**Prediction error against the scripted opponent's truth, all flags off then all on.** Whole-lap trajectories only, every
waypoint with an estimate, from `examples/fix_eval.rs` on the recorded pipeline inputs. The truth is the formula that
generated the data, without its scripted excursions, so following an excursion counts as error. Numbers are not
timing-sensitive.

| Scenario | vs RMSE (m/s) | vs max (m/s) | d RMSE (m) | d max (m) |
|---|---|---|---|---|
| `nominal` | 0.383 to 0.076 | 4.35 to 0.39 | 0.0104 to 0.0047 | 0.090 to 0.018 |
| `wrap_first_half` | 0.079 to 0.078 | 0.45 to 0.45 | 0.0064 to 0.0047 | 0.069 to 0.017 |
| `dropouts` | 0.078 to 0.076 | 0.41 to 0.41 | 0.0077 to 0.0049 | 0.105 to 0.018 |
| `off_trajectory` | 0.252 to 0.092 | 3.27 to 0.51 | 0.1544 to 0.1556 (**slightly worse**) | 0.473 to 0.473 |
| `dirty` | 0.483 to 0.086 | 4.58 to 0.40 | 0.0619 to 0.0049 | 0.996 to 0.020 |
| `sparse_fast` | 2.846 to 0.687 | 12.57 to 4.50 | 0.0085 to 0.0072 | 0.091 to 0.033 |
| `sparse_visibility` | 0.547 to 0.133 | 2.65 to 0.36 | 0.0111 to 0.0078 | 0.096 to 0.034 |
| `short_gaps` | 0.524 to 0.075 | 4.62 to 0.43 | 0.0117 to 0.0045 | 0.122 to 0.019 |
| **All** | **0.975 to 0.235** | **12.57 to 4.50** | **0.0634 to 0.0590** | **0.996 to 0.473** |

The `off_trajectory` d error is the scripted excursion itself, so all settings show it.

**How `fix_gp_sanity` was chosen** (`examples/fix_explore.rs`, the 73 fits recorded with flags off, 4 runs each with 1e-13
noise to count unstable fits):

| Candidate | Mean RMSE | Worst RMSE | Mean evaluations | Unstable fits | Out of range |
|---|---|---|---|---|---|
| Original start and bounds | 0.293 | 3.49 | 22.1 | 2 | 0 |
| **Scaled start (chosen)** | 0.293 | 3.76 | 19.6 | 0 | 3 |
| Scaled start, length scale capped at half the data's span | 0.293 | 3.76 | 16.6 | 0 | 3 |
| Length scale cap only | 0.275 | 3.76 | 18.8 | 0 | 3 |
| Scaled start, noise floor and cap | 0.293 | 3.76 | 16.0 | 0 | 3 |

Scaled start alone removes the flat profiles and the instability, reaching far better likelihood on the failing fits
(-437 against -625 at n=257). The cap and floor changed nothing further that mattered, so I kept the fix minimal. Better
optimization alone does not fix the error, though: on `sparse_fast` the better optimum overshoots to 27 m/s across gaps
in the data, so the range rule is needed too.

**How often a good fit is wrongly rejected.** With scaled start and the range rule on those 73 fits, calling a fit good if
its RMSE against the truth is under 1.0 m/s:

| | Good fit | Bad fit |
|---|---|---|
| Rejected | **0** | 3 |
| Kept | 68 | 2 |

The 2 kept bad fits are `sparse_fast` at n=257 and n=263. They stay within range because of the 0 m/s samples, which
`fix_lap_count_gap` removes. An earlier version of the rule counted the whole grid and rejected 5 more half-lap fits in the pipeline runs. The one I
inspected (`nominal` n=136) had its data ending at the finish line, with the zero-mean GP falling towards 0 past it. That is why it counts only points
inside the data's span. The prediction past the data is left to `fix_gp_prune`.

**What these fixes cannot be sure of:**

- **Thin evidence for the rule.** Only 3 rejections were seen, all in one scenario, and 68 of the 73 fits come from easy
  data. The margin of a quarter of the range is chosen on these fixtures, not derived. A real opponent could trip it or
  slip past it. A rejected fit also leaves stale speeds until the next accepted one.
- **Use them together.** Alone, `fix_gp_sanity` raises the worst error (12.57 to 18.58 m/s) and `fix_gp_prune` raises `sparse_fast`
  vs RMSE (2.85 to 3.06). The large gain needs them combined with `fix_lap_count_gap`.
- **Synthetic truth.** The scripted opponent follows a smooth profile with Gaussian noise, not a real tracker. `sparse_fast` is
  also partly unobservable: at twice raceline speed, 5.8% of waypoints exceed the collector's 15 m/s gate.
- **Racing effect unmeasured.** Lower prediction error is measured; whether it improves racing needs closed-loop runs. A
  more accurate speed may change how often the planner overtakes or trails.
- **Rounding.** With `fix_gp_sanity` the 73 fits were stable in these runs, but near-singular paths are still possible on other data.
- **Node coverage.** The nodes were rebuilt and `ros2 param get` and a wrong-type start were checked. No full pipeline smoke test
  was run with the flags on; the values come from the library tests and `fix_eval`.

**Decided not to fix**, as outside these defects or not clearly wrong:

- The 15 m/s gate and the 3 s wait with no predictor (bug 6). Fixing the wait means choosing whether to launch the predictor.
- `predictor_opponent_trajectory`'s GP does not read `fix_gp_sanity`. It is not launched, and its 30-point fits showed no such failure.
- `d_var` and `vs_var` holding standard deviations (bug 11), since renaming or squaring changes a message's meaning for peers.
- The second publish's `lap_count` (bug 5), `speed_offset` being unused (bug 12), and the first detection being skipped in wrapping.
- The zero-mean GP itself. Subtracting the mean would be a cleaner model, but it is a larger change that this data does not require.
