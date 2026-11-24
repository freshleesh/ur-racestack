# unicorn-globalplan

The binary `unicorn-globalplan` turns a saved map into `global_waypoints.json` in the original's schema:

```
target/unicorn-globalplan/release/unicorn-globalplan --stack-root ../unicorn-racing-stack --map f --output out.json
```

`--output` is required, so the map's own file is overwritten only if you name it. It also takes `--sim`, `--reverse`, `--map-dir`, `--params` and `--timing`.

**The default path**, from `raceline_generator.launch.xml` (`create_map=false`, `create_global_path=true`, `enable_mintime` default false), `global_planner_params.yaml` and `global_planner_node.py:591`: PNG, 9x9 opening, Lee skeleton, shortest closed contour, Savitzky-Golay smoothing, watershed bounds, `prep_track` (FITPACK), IQP minimum curvature, a second IQP, shortest path, velocity profile, JSON.

**The minimum-time optimizer is not on this path.** It runs only with `enable_mintime:=true`, and the port refuses that with `PlanError::MintimeNotPorted`.

## 1. Ported

| Original | Lines | Rust module |
|---|---:|---|
| `gb_optimizer/global_planner_node.py` | 1381 | `planner.rs` (`GlobalPlanner`), saved-map mode only |
| `gb_optimizer/global_trajectory_publisher.py` | 153 | `publisher.rs` (`GlobalRepublisher`) |
| `gb_optimizer/readwrite_global_waypoints.py` | 164 | `output.rs` (`GlobalWaypointsFile`) |
| `global_racetrajectory_optimization/trajectory_optimizer.py` | 602 | `optimizer.rs`, the `mincurv_iqp` and `shortest_path` branches |
| `helper_funcs_glob/src/prep_track.py`, `import_track.py`, `interp_track.py`, `check_traj.py`, `calc_min_bound_dists.py` | 109, 75, 54, 144, 71 | `optimizer.rs`, `tph.rs` |
| `race_utils/f110_utils/libs/vel_planner/vel_planner/vel_planner.py` | 645 | `vel_planner.rs`, closed and unclosed, ggv and `loc_gg` |
| `creating_autonomous_car/planner/planner/centerline_extractor.py` | 551 | `teaching.rs`, computation only (see below) |
| `creating_autonomous_car/planner/planner/track_bounds.py` | 100 | `teaching.rs` (`min_distances`) |
| `creating_autonomous_car/planner/planner/trajectory_optimizer.py` | 234 | `teaching.rs`, helpers only (see below) |

**The `creating_autonomous_car` files:**

- `centerline_extractor.py` and `track_bounds.py` are complete, with no TODOs. Their CSV reading and writing, markers and plots are not ported.
- `trajectory_optimizer.py` **is a student skeleton.** `_optimize` is a TODO that raises `NotImplementedError`, confirmed by calling it. Only `_resample_uniform`, `_geom` and `_speed_profile` are ported.
- `waypoint_publisher.py` (330 lines) works but has TODOs: `s_m` is a plain cumulative distance and `d_m` stays 0. Only that `s_m` calculation is ported (`teaching::cumulative_s`).

Third-party code on the default path, also ported in this crate:

| Original | Rust | Note |
|---|---|---|
| `trajectory_planning_helpers` 0.79: `spline_approximation`, `calc_splines`, `calc_spline_lengths`, `interp_splines`, `create_raceline`, `calc_head_curv_an`, `calc_head_curv_num`, `interp_track_widths`, `normalize_psi`, `opt_min_curv`, `iqp_handler`, `opt_shortest_path`, `calc_ax_profile`, `calc_t_profile`, `conv_filt`, `import_veh_dyn_info` | `tph.rs`, `vel_planner.rs`, `config.rs` | Closed tracks only, as the planner uses them |
| `quadprog` (`solve.QP.c`, `qr-update.c`, `linear-algebra.c`) | `qp.rs` | Line-by-line Goldfarb-Idnani port. No external crate |
| FITPACK `clocur`, `fpclos`, `fpbacp`, `fpbspl`, `fpdisc`, `fpgivs`, `fprota`, `fprati`, `fpknot`, `splev` | `fitpack.rs` | Read from scipy v1.17's Fortran, because the v1.18 tree no longer has it at that path. Checked against the installed scipy 1.18.1 |
| `scipy.optimize.fmin` | `nelder_mead.rs` | One variable |
| `scipy.signal.savgol_filter` | `savgol.rs` | Polynomial order 3 |
| `skimage.morphology.skeletonize(method='lee')` | `skeleton.rs` | 2-D input. Tables from the 0.26 `.pyx.in` |
| `cv2.findContours(RETR_CCOMP, CHAIN_APPROX_NONE)` | `contours.rs` | Port of OpenCV 5 `contours_new.cpp`, including output order |
| `cv2.morphologyEx(MORPH_OPEN)`, `cv2.distanceTransform(DIST_L2, 5)`, `cv2.flip`, `cv2.imread` | `image_ops.rs` | |
| `np.interp`, `np.linspace`, `np.gradient` | `np.rs` | `np.interp` copies numpy's search path, because its `xp` can be non-monotonic. Candidate to move to `unicorn-core` |

Two deliberate differences from how the original computes things, both checked against it:

- **Spline system.** TPH inverts a dense 4N x 4N matrix. The port solves the equivalent cyclic tridiagonal system in the first derivatives, and builds `H = E'E`, `f = 2E'k` instead of TPH's dense products. TPH's own `H` and `f` satisfy these to 5e-16 relative.
- **Watershed.** `watershed(-dist, markers, mask)` with one marker label fills exactly the mask pixels 4-connected to the markers, so the port uses a flood fill. A closed polyline is always one label. The markers use a 3x3 brush rather than `drawContours(thickness=2)`. The two could differ only if a separate mask component touched the brush edge and not the 2 px line.

`trajectory_optimizer` is split so that one `prep_track` result serves all three optimizer runs. The original recomputes it three times from the same CSV.

## 2. Not ported

| What | Why |
|---|---|
| `opt_mintime_traj/` (`opt_mintime.py` 1035 lines plus friction map helpers) and `powertrain_src/` (Battery, EMachine, Inverter, Radiators, 1163 lines) | Not on the default path. Needs casadi and IPOPT |
| `mintime` and plain `mincurv` branches of `trajectory_optimizer` | Not on the default path; `mincurv_iqp` calls `opt_min_curv` directly |
| `main_globaltraj.py`, `main_gen_frictionmap.py`, `frictionmap/`, `export_traj_*.py`, lap-time matrix | Not called by the node, or disabled in it (`use_lap_time_mat: False`) |
| `global_trajectory_tuner.py` (669), `global_trajectory_tuner_helpers.py` (496), `pop_up_display.py` (81) | Interactive RViz and Tk tool from a separate launch (`raceline_tuner.launch.xml`), not part of generation |
| `create_map=true` mode: live `/map`, keyboard prompt, lap counting (`pose_cb`, `at_init_pos_check`), writing `pf_map.png`, `finish_map.sh` | Needs live ROS input and is not started by `raceline_generator`. `GlobalPlanner::new` returns `CreateMapNotPorted`. `extract_centerline` does keep the `cent_length` check |
| Sector slicing (`speed_scaling.yaml`, `ot_sectors.yaml`) | Those are separate nodes in the same launch, reported in `unicorn-tools`. **This CLI writes only `global_waypoints.json`** |
| Markers published to RViz, matplotlib plots, `write_centerline`'s CSV files | Debug output and intermediates. The markers stored in the JSON are ported |
| Open tracks in `calc_splines` and `opt_min_curv`; FITPACK `s = 0` (returns an error), `task != 0`, user knots; `min_track_width` | Never reached with the planner's settings |
| `dkappa`, spline lengths and psi per IQP iteration | The handler returns them and the caller discards them |

Nothing on the default path is left unfinished.

## 3. Verification

**Fixtures.** `baseline/gen_unicorn-globalplan_fixtures.py` runs the original node end to end without ROS and records every stage. `baseline/gen_globalplan_units.py` calls individual original functions. Versions: numpy 2.2.6, scipy 1.18.1, scikit-image 0.26.0, cv2 5.0.0 (with IPP), TPH 0.79, quadprog 0.1.14. The script suppresses the optimizer's `os.makedirs` under the stack and redirects the JSON, so nothing is written under `unicorn-racing-stack`.

**Tests:** `CARGO_TARGET_DIR=target/unicorn-globalplan cargo test --release -p unicorn-globalplan`. 40 tests pass (28 unit, 10 pipeline, 2 driving). `cargo clippy` is clean for this crate.

**The noise floor is not zero.** A fresh run of the original against the committed `maps/f/global_waypoints.json` differs by up to:

| Field | Python vs committed |
|---|---:|
| x, y | 2.1e-11 m |
| kappa | 5.6e-10 |
| vx | 5.6e-10 |
| ax | 2.1e-8 |

So Rust cannot be expected to match below this, and the tolerances sit just above it.

**Rust against a fresh run of the original, by stage (max absolute difference):**

| Stage | Tolerance | Map `f` | Map `map_test` |
|---|---:|---:|---:|
| Flipped map, opening, skeleton | exact | exact | exact |
| Contour centerline (cells) | exact | exact | exact |
| Smoothed centerline (cells) | 2e-9 | 7.0e-11 | 8.8e-10 |
| Track bounds (m) | 1e-13 | 3.6e-15 | 1.8e-15 |
| Centerline with track widths (m) | 1e-9 | 4.6e-12 | 1.4e-11 |
| `prep_track` reftrack (m) | 1e-8 | 4.6e-12 | 1.4e-11 |
| `prep_track` normals | 1e-9 | 8.3e-14 | 3.9e-13 |
| Alpha, all 40 IQP iterations (m) | 1e-6 | 8.4e-11 | 1.6e-11 |
| QP add/drop counts differing, of 40 | none allowed in unit QPs; printed here | 0 | 0 |
| IQP full trajectory (largest is ax) | 3e-7 | 2.5e-8 | 1.0e-8 |
| IQP curvature (rad/m) | 1e-7 | 4.6e-10 | 1.6e-10 |
| IQP velocity (m/s) | 1e-7 | 1.3e-9 | 2.0e-10 |
| IQP lap time (s) | 1e-8 | 3.0e-10 | 3.1e-11 |
| Shortest-path alpha (m) | 1e-9 | 4.5e-12 | 1.4e-11 |
| Shortest-path trajectory | 3e-7 | 2.4e-8 | 1.8e-9 |
| Shortest-path velocity (m/s) | 1e-7 | 1.8e-10 | 3.8e-11 |
| Shortest-path lap time (s) | 1e-8 | 1.0e-10 | 2.0e-12 |
| `map_info_str` | exact | exact | exact |

**Against the committed files:**

| File | Run with | Geometry (s, x, y, d) | psi, kappa, vx, ax | `map_info_str` |
|---|---|---:|---:|---|
| `maps/f` | current yaml | 1.1e-11 | 5.0e-8 | exact |
| `maps/map_test` | `safety_width = 0.6` | 2.7e-11 | 1.8e-8 | exact |
| `maps/map_test` | current yaml (1.0) | **does not match** | | |

**The committed `map_test` file does not come from the current yaml.** Its centerline matches at the yaml's width, but its IQP (866 waypoints, 22.1794 s) and shortest path only reproduce at `safety_width = safety_width_sp = 0.6`. The current `safety_width: 1.0` gives 885 waypoints and 23.6978 s, in both the original and the port. Regenerating this map from the current yaml therefore changes the line. A test records this.

**The QP solver against quadprog.** On 31 random QPs (with degenerate active sets and equality constraints) the solutions are bit-identical (worst difference 0.0), and the objective, multipliers, active set and iteration counts match. Infeasible and non-positive-definite inputs give the same failures. On the real problems, all 40 IQP iterations on each map have identical add/drop counts.

**Other cases compared against the original:**

- `reverse_mapping` on `f`: geometry 2.3e-11, dynamics 2.4e-8.
- `findContours`: nested holes, foreground on the image border, a single pixel, an empty image, and 400 separate pixels so the 7-bit label wraps. Points, order and hierarchy are exact.
- Skeleton on 14 synthetic images, morphology and distance transform on 5: exact.
- FITPACK with k = 1 to 5 and s from 1e-9 to 1e6: knots to 1e-13, `ier` equal, `fp` within 1e-9, including extrapolation.
- `np.interp` with out-of-order `xp`: exact. Nelder-Mead: 1e-12. Velocity planner, all 8 configurations: 1e-12.
- JSON: same keys in the same order as the committed file, parsed into the same types.
- Yaml parsing is exercised by the same runs; the `PlannerParams` defaults were copied from the source and are not compared. Bad inputs (missing files, blank map, short origin) return errors without panicking.

**Can the car drive it?** `tests/drive.rs` writes the Rust line into a scratch stack root and runs `unicorn_stack::timetrial` for 60 s with scan noise off:

| Line | Laps (s) | Collisions | Mean / max \|d\| (m) |
|---|---|---|---|
| `f`, Rust | 18.53, 18.26, 18.28 | none | 0.038 / 0.093 |
| `f`, committed | 18.53, 18.26, 18.28 | none | 0.038 / 0.093 |
| `map_test`, Rust (`safety_width` 1.0) | 24.39, 24.14 | none | 0.048 / 0.147 |
| `map_test`, committed (`safety_width` 0.6) | 22.79, 22.54 | none | 0.046 / 0.149 |

The `map_test` lap times differ because the lines were made with different safety widths, not because of the port.

**Unverified, or weaker than the rest:**

- **Colour and 16-bit PNGs.** Both maps are 8-bit greyscale. Colour uses OpenCV's formula but was not compared; 16-bit goes through the `image` crate's conversion and may differ.
- **`cv2.distanceTransform` depends on the build.** The installed cv2 uses a single-precision path (IPP), and the port matches it exactly. An OpenCV build without IPP gives fixed-point results that differ by about 3e-4 cells at 40 diagonal steps. This only affects the fallback path and the teaching extractor.
- **The teaching extractor's widths are not exact.** 268 of 1680 differ on `f`, worst 0.0205 m. `astype(int)` truncates smoothed coordinates that are integers to within rounding, and scipy's `lstsq` and this port differ by about 1e-10 cells. Given the original's coordinates, the lookup is exact. The default path uses that truncation only for the marker pixels, and its bounds are exact.
- **The watershed marker difference** is shown only by identical bounds on `f`, `map_test` and reversed `f`.
- **`teaching::cumulative_s`** was not compared. `publisher.rs` was exercised on the committed file but not compared against a running ROS node.
- **The driving test uses the Rust controller and simulator with no noise.** The original Python controller was not run on the Rust line, and nothing was run on a real car.
- **The CLI binary** was run by hand on both maps and has no test of its own. The library behind it is tested.

## 4. Measured improvements

Same inputs, same machine, one pinned core. The machine was shared with other work (load average 24 to 42), so the Python spread is real noise. Rust is 5 runs and Python 3.

```
taskset -c 29 target/unicorn-globalplan/release/unicorn-globalplan --stack-root ../unicorn-racing-stack --map <map> --output out.json --timing t.json
taskset -c 29 baseline/.env/bin/python baseline/gen_unicorn-globalplan_fixtures.py --map <map> --quiet --out out.json --timing t.json
```

| Total process time (s) | Rust, 1 core | Python, 1 core | Python, unpinned (1 run) |
|---|---:|---:|---:|
| `f` | 1.45 to 1.46 | 31.4 to 37.6 | 92.8 (2423 s user CPU) |
| `map_test` | 3.43 to 3.45 | 39.9 to 40.2 | 102.4 (2532 s user CPU) |

| Peak RSS (MB, one run) | Rust | Python, 1 core |
|---|---:|---:|
| `f` | 19.0 | 459 |
| `map_test` | 33.8 | 516 |

Giving Python more cores made it about 2.5x slower here, with BLAS threads spinning on the loaded machine. Python's total includes about 1 s of imports and its unconditional debug figure (bug 1).

**Per stage, in ms (median; Python on one core):**

| Stage | `f` Rust | `f` Python | `map_test` Rust | `map_test` Python |
|---|---:|---:|---:|---:|
| Opening | **2.9** | **0.6** | **33** | **2.5** |
| Skeleton | 20.5 | 54 | 118 | 309 |
| Extract centerline | 0.40 | 7.4 | 4.0 | 19 |
| Smooth centerline | 0.20 | 1.4 | 3.2 | 2.9 |
| Track bounds | 4.1 | 38 | 43 | 171 |
| `prep_track` (Rust once, Python three times) | 4.2 | 1486 | 5.5 | 1162 |
| IQP handler, both runs | 1362 | 33658 | 3138 | 35794 |
| of which QP solves | 1081 | 1452 (with SP) | 2780 | 2966 (with SP) |
| Shortest path QP | 46 | 61 | 62 | 65 |
| Velocity profile, 3 runs | about 1.3 | 94 | about 1.6 | 76 |
| Write JSON | 9.7 | 379 | 20 | 777 |

**Where Rust is not better:**

- **Opening is 5x to 13x slower than cv2.** cv2 uses SIMD; this is a plain sliding filter. It costs under 1% of the total.
- **The QP solver is about the same speed as quadprog.** It is the same algorithm in compiled code, with 1081 ms against about 1400 ms on `f` and 2780 ms against about 2900 ms on `map_test`. The QP is 74% to 81% of Rust's runtime.
- **Smooth centerline on `map_test` is about level** (3.2 ms against 2.9 ms).

The gain is in everything around the QP: TPH's dense 4N x 4N inverse and matrix products, `fmin` in Python, the repeated `prep_track`, and JSON writing.

Half of the Rust runtime is the second IQP, whose result is discarded (bug 3).

## 5. Bugs found in the original

Line numbers are for `global_planner_node.py` unless a file is given. All are preserved unless stated.

1. **:458-461, unconditional debug figure.** `plt.subplots(...)` and `plt.show()` run on every generation, marked `! For debugging`. With a display, this blocks until the window is closed. Not ported, as a plot.
2. **:640, the watershed fallback always crashes.** When there are not exactly two closed contours, the node logs that it will use the distance transform and sets `watershed = False`. The later `add_dist_to_cent` then gets `dist_transform=None` and `bound_r=None`, raises `IOError("No closed contours found...")`, and nothing catches it, so no JSON is written. Input: `baseline/fixtures/globalplan_synth/synth.png`, a track with a pillar. The port returns `PlanError::FallbackHasNoBounds` at the same point. **Decision for you:** the fallback looks intended to work, and fixing it would be a small change.
3. **:633-647, the second IQP is wasted.** Its only output goes to `/tmp/map_centerline_2.csv`, which nothing reads since the shortest path was changed to use `map_centerline` (comment at :649). With the yaml's `safety_width == safety_width_sp`, it repeats the first IQP exactly. It is about half of the runtime on both sides. **Decision for you:** it could be removed; its only remaining effect is that it can raise an error.
4. **Committed `map_test/global_waypoints.json` is stale relative to the yaml** (`safety_width` 0.6 against 1.0, see section 3).
5. **:1120, index-based `np.interp`.** In the fallback branch, `np.interp(arange(len(meter)), arange(len(width)), width)` does not rescale. It copies the first values and then holds the last, so widths belong to the wrong points when the lengths differ. Only reachable on the path that crashes in bug 2.
6. **`trajectory_planning_helpers/opt_min_curv.py:199-206, 308`, factor of two in the objective (third-party code).** `H = E'E` and `f = 2E'k` come from the cost `x'Hx + f'x`, but quadprog minimises `0.5 x'Hx + f'x`. The solver therefore minimises `||Ex + 2k||^2`, whose unconstrained optimum is curvature `-k` rather than 0. The algebra was checked numerically (5e-16). Measured in section 8: it matters for one QP, but barely changes the final line.
7. **`helper_funcs_glob/src/check_traj.py:57-60`, stray `[0]`.** `interp_track(...)[0]` keeps one point per bound, so the printed "minimum distance to boundaries" is measured against two points. Advisory only.
8. **`vel_planner.py:470`, unflipped limits.** In backward passes, radii, lengths and mu are flipped but `p_ggv` is not, so `loc_gg` limits come from the wrong end. Not reached in ggv mode, which the planner uses.
9. **`vel_planner.py:346`, wasted iterations on zero curvature.** `kappa == 0` gives `inf / inf = NaN`, so the convergence test always fails: 100 iterations and a "did not converge" message. The result is still fine.
10. **`iqp_handler.py:123`, no iteration limit.** It loops forever if the curvature error stays above the limit. **Fixed in the port**, which returns an error after 1000 iterations. This does not change results for inputs that finish. `qp.rs` has a similar guard that quadprog lacks.
11. **`trajectory_optimizer.py:140`, writes into the source tree.** It creates `outputs/` inside the package. It also uses fixed `/tmp/map_centerline*.csv` paths (:116), so two planners running at once overwrite each other. Not ported: the port passes arrays.
12. **`global_planner_node.py:925`, uncaught `max()` on an empty list.** This happens if no marker falls inside the mask. The port returns `PlanError::NoTrackMask`, which is only reasonable on a broken map.
13. **`creating_autonomous_car/.../centerline_extractor.py:272`, crash on short tracks.** It clamps the filter length, then raises a broadcast `ValueError` when the slices no longer fit (30 points raises). The port returns the unmerged filter output, because it must not panic.

**Observation, not necessarily a bug:** the shortest-path line reaches `|kappa| = 109.9 rad/m` on `f`, against a limit of 1.5. The original prints this as a warning too. The node's 7-point average of alpha does not bound it.

## 6. Follow-ups for the ROS 2 node layer

**`GlobalPlanner` (`global_planner_node`), launched as `global_planner`.** It runs once and exits in saved-map mode, so it has no timer. `rate` only paces the mapping loop that was not ported.

- Parameters and defaults: `racecar_version` "NUC2", `rate` 20.0, `test_on_car` false, `safety_width` 0.8, `safety_width_sp` 0.8, `occupancy_grid_threshold` 50, `show_plots` false, `create_map` true, `create_global_path` true, `map` "", `map_dir` "", `reverse_mapping` false, `required_laps` 1, `enable_mintime` false. The stack's yaml sets rate 10, `test_on_car` true, widths 1.0, threshold 10, `required_laps` 1. The launch sets the rest.
- Input files: `<map_dir>/<map>.yaml`, `<map_dir>/<map>.png`, `stack_master/config/<racecar_version>/racecar_f110.ini` and `veh_dyn_info/*.csv`.
- Subscriptions, used only with `create_map=true`: `/map` (`OccupancyGrid`, depth 1, `TRANSIENT_LOCAL`, `KEEP_LAST`); `/base_link_pose_with_cov` (`PoseWithCovarianceStamped`, depth 10).
- Publishers, all depth 10 and default QoS, filled from `PlanResult.file` and `.est_lap_time_sp`:

| Topic | Type |
|---|---|
| `global_waypoints` | `WpntArray` |
| `centerline_waypoints` | `WpntArray` |
| `global_waypoints/shortest_path` | `WpntArray` |
| `centerline_waypoints/markers` | `MarkerArray` |
| `global_waypoints/markers` | `MarkerArray` |
| `global_waypoints/shortest_path/markers` | `MarkerArray` |
| `trackbounds/markers` | `MarkerArray` |
| `map_infos` | `String` |
| `map_ready` | `Bool` |
| `estimated_lap_time` | `Float32` |

- The slicers in the same launch wait on these topics, so they must be published as well as written to JSON.
- The original resolves the output path through colcon symlinks (`_waypoints_path`). The node must do that itself and pass it to `GlobalWaypointsFile::write`.
- `create_map=true` still needs a node-level decision (section 2).

**`GlobalRepublisher` (`global_republisher_node`), launched from `base_system.launch.xml`.**

- Timer: 2.0 s, calling `step()`.
- Parameter: `map`, undeclared but allowed. If it is set, seed with `from_file`; a missing file is only a warning. The node sets a `track_length` parameter from `glb_wpnts_cb`.
- Subscribes and republishes, all depth 10: `/global_waypoints`, `/global_waypoints/markers`, `/trackbounds/markers`, `/global_waypoints/shortest_path`, `/global_waypoints/shortest_path/markers`, `/centerline_waypoints`, `/centerline_waypoints/markers`, `/map_infos`, `estimated_lap_time` (`Float32`; `publisher.rs` holds it as f64), `/lattice_viz`.
- It subscribes to the same names it publishes, as the original does.

**Shared-code candidates:** `np::interp` and `linspace`, `qp`, `fitpack`, `image_ops`, and the marker and JSON types in `output.rs`. `unicorn_core::GlobalWaypoints::load` parses with serde_json's default float parser, which can be one ulp off; that is harmless for driving, but this crate's tests enable `float_roundtrip`.

## 7. ROS 2 nodes

Domain 18, built and run in docker against ROS 2 Jazzy with CycloneDDS. Every topic below is reliable, volatile, depth 10, like the original; `ros2 topic info -v` confirmed reliable and volatile on `/trackbounds/markers`.

| | `global_trajectory_publisher` | `global_planner_node` |
|---|---|---|
| Source | `ros/src/bin/global_trajectory_publisher.rs` | `ros/src/bin/global_planner_node.rs` |
| Node name | `global_republisher_node`, launched as `global_republisher` | `global_planner_node`, launched as `global_planner` |
| Runs | 2 s timer, forever | Once, then exits |
| Inputs | `stack_master` share `maps/<map>/global_waypoints.json`; subscribes to every topic it publishes (it hears itself, as the original does) | `<map_dir>/<map>.yaml` and `.png`, `config/<racecar_version>/` |
| Publishes | `global_waypoints`, `global_waypoints/markers`, `global_waypoints/shortest_path`, `global_waypoints/shortest_path/markers`, `/centerline_waypoints`, `/centerline_waypoints/markers`, `trackbounds/markers`, `map_infos`, `estimated_lap_time`, `/lattice_viz` | The same without `/lattice_viz`, plus `map_ready` (created, never published in this mode, as in the original). Also writes `global_waypoints.json` |
| Parameters | `map`, `markers` (new, default true); sets `track_length` | All of section 6, `markers` (new, default true). `create_map=true` or `enable_mintime=true` exits with a clear error |

`stack_master` is found through `AMENT_PREFIX_PATH`, and JSON paths follow colcon symlinks to the source folder, as the original does (`output::package_share_dir`, `resolve_source_map_dir`, `waypoints_path`).

**Marker topic used as data: `/trackbounds/markers`.** `sector_slicer` and `ot_sector_slicer` read `pose.position` of each marker, so it stays one SPHERE per point and is published whatever `markers` says. With `markers:=false` the other marker topics go quiet, and the republisher still sends the waypoints; the original's rule of sending them only together with their markers applies when `markers` is true. All marker topics stay per point by default, because they come straight from the JSON.

**Differences from the original, none in the computed data:**

- **The planner waits for its peers.** Its topics are volatile and it publishes once. The original took 30 s or more, so the slicers in the same launch were always up first; this port takes about 2 s and would beat them. After computing, it waits up to 10 s until `/global_waypoints`, `/global_waypoints/shortest_path` and `/trackbounds/markers` each have a subscriber, then 2 s more for a second late subscriber, then publishes. A run with no subscribers therefore takes about 14 s.
- **All publishing happens after the computation**, in the original's order, rather than spread through it.
- **The planner does not subscribe to `/map` or `/base_link_pose_with_cov`**, which only the unported `create_map=true` mode uses.
- **Failures end the planner** with the error logged and exit code 1, because it is one-shot and has nothing to keep running for. The original also ends: it returns for "no closed contours" and raises for the rest, including the fallback in bug 2.
- **The republisher does not die on a bad JSON or a missing `stack_master`**; it logs and republishes what arrives. The original raises on both.

`publisher.rs` became generic over message types, so the node converts the JSON once at startup. `Republish` and `step(with_markers)` changed for the `markers` switch.

**What the smoke test confirmed** (real binaries in one container, read by a throwaway rclpy subscriber):

| Case | Result |
|---|---|
| Planner on `f`, launch-style args, subscriber up | Exit 0, renamed `global_planner`, 9 topics each received once. `/trackbounds/markers` has 3404 markers, position difference 0.0 from the committed file. 778 / 740 / 864 waypoints. `map_infos` as committed |
| JSON path through a symlinked share | Written to the symlink's target folder. Keys and `map_info_str` as committed, x within 7.9e-12 |
| Planner, no subscribers, `markers:=false` | Waits 10 s, publishes, writes JSON, exit 0 (13.7 s) |
| Planner, default `create_map`, `enable_mintime:=true`, missing map | Exits with a clear error |
| Planner on the fallback map | Logs "No closed contours found...", exit 1, matching bug 2 |
| Republisher, `map:=f` | `ros2 node list` shows `/global_republisher`. 9 topics at 2.0 s. `track_length` from `ros2 param get` is 77.65297395036193. 2.3% CPU, 27 MB |
| Republisher, `markers:=false` | 6 topics: waypoints, track bounds (3404, per point), `map_infos`, lap time. No other markers |
| Republisher, `map:=nosuch` | Warns and stays up. Republishes `/map_infos`, `/global_waypoints` and `/global_waypoints/markers` sent with `ros2 topic pub` |

**Not exercised:**

- The launch files themselves: arguments were passed by hand in the same form.
- The real `sector_slicer` and `ot_sector_slicer` against these nodes, so the wait above was only seen with the test subscriber. Two slicers starting more than 2 s apart could still have the later one miss the planner's single publish.
- `/lattice_viz` with real data, the `SIM` config and `reverse_mapping` through the node (both are covered in the library), and the map with 11559 bound markers (`map_test`) through the nodes.
- The FastDDS middleware.

## 8. Fixes

All flags default to `false`, and with them off the parity tests pass unedited. They are fields of `unicorn_globalplan::PlannerParams`. Each is also a ROS parameter of the same name on `global_planner_node`, read at startup: `-p fix_skip_second_iqp:=true`, or in the params yaml. The CLI takes them through `--params`. Tests are in `crates/unicorn-globalplan/tests/fixes.rs`; run with `--nocapture` to see the numbers.

| Flag | Defect | What changed | Test | Before | After | Known risk | Recommendation |
|---|---|---|---|---|---|---|---|
| `fix_skip_second_iqp` | `global_planner_node.py:633-647` | Does not run the IQP that only feeds an unread CSV | `skip_second_iqp_*` | `f` 1.70 s, `map_test` 4.05 s CPU | `f` 0.89 s, `map_test` 2.33 s CPU; JSON byte-identical | A `safety_width_sp` the IQP cannot satisfy no longer aborts the run | **Enable** |
| `fix_watershed_fallback` | `:640`, `:1120` | The run finishes on the fallback; width comes from the point's own pixel | `watershed_fallback_fails_off_and_works_on`, `fallback_widths_come_from_the_right_points` | Always fails; width error 0.870 m | JSON written; width error 7e-8 m; car drives with no collision | **The line circles the pillar, not the track** | Crash fix only; not a usable lap yet |
| `fix_tph_objective` | `opt_min_curv.py:199-206,308` | `f = E'k` rather than `2E'k` | `tph_objective_one_qp_step_*`, `tph_objective_measured_on_both_maps` | See table below | See table below | Slightly slower lines; makes committed lines non-reproducible | **Do not enable** |

### `fix_skip_second_iqp`

- The JSON is byte-identical with the flag on and off, on both maps, compared both by test and with `cmp` on the CLI output. It also holds when `safety_width_sp` differs from `safety_width` (`f`, 1.0 and 0.7), so nothing reads the second IQP.
- CPU time, user plus system, 5 runs on one pinned core:

| Map | Off (s) | On (s) | Saved |
|---|---:|---:|---:|
| `f` | 1.66 to 1.73 | 0.88 to 0.90 | 48% |
| `map_test` | 4.00 to 4.06 | 2.28 to 2.42 | 43% |

- I report CPU time because the machine was at load average 130 to 190, and wall-clock runs varied by a factor of 3.
- **The one behaviour change:** with `safety_width_sp` 1.4 on `map_test`, the second IQP fails and aborts the run with the flag off. With it on, the run finishes, because the shortest path clamps its bounds instead. If that abort served as a check on the width, it is gone.

### `fix_watershed_fallback`

On `baseline/fixtures/globalplan_synth/synth.png`:

- **Off:** `PlanError::FallbackHasNoBounds`, no JSON, as in the original.
- **On:** JSON written, with bounds from the optimizer. Through the node: exit 1 with the flag off, exit 0 and a JSON with it on.
- **Widths:** against the distance at each point's own pixel, the original's index-based values are off by up to 0.870 m (186 cells mapped to 106 points). The fixed values are within 7e-8 m.
- **Simulator (90 s):** no collision, laps of about 3.02 s.

**What the flag does not fix.** Those 3 s laps are 10.6 m around the pillar, with every centerline point within 2.08 m of it. `extract_centerline` takes the shortest closed contour, and a pillar adds a skeleton loop around itself that is always shorter than the real lap. A pillar is also what triggers this fallback, so I expect this result on any such saved map, though `synth` is the only one I tried. The flag turns a crash into a valid closed line, not into a racing line for that track. Fixing the lap choice would be a separate behaviour change, and with `cent_length = 0` on this path there is no driven length to pick the lap by. I did not make that change.

### `fix_tph_objective`

Same inputs on both settings, with `fix_skip_second_iqp` on so runs are comparable. Simulated: 90 s time trial, no noise, mean of laps after the first. Lap times are resolved to 0.0125 s.

| Map, `safety_width` | Fix | Length (m) | Max \|kappa\| | Integral kappa^2 ds | Est. lap (s) | Sim. lap (s) | Max \|d\| (m) | Clearance (m) | Final curv. error |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `f`, 1.0 | off | 77.65 | 0.663 | 4.406 | 17.916 | 18.275 | 0.093 | 0.487 | 0.0007 |
| `f`, 1.0 | on | 77.74 | 0.679 | 4.412 | 17.947 | 18.312 | 0.137 | 0.486 | 0.0001 |
| `map_test`, 1.0 | off | 88.38 | 1.229 | 11.186 | 23.698 | 24.138 | 0.147 | 0.468 | 0.0002 |
| `map_test`, 1.0 | on | 88.38 | 1.228 | 11.187 | 23.698 | 24.138 | 0.150 | 0.468 | 0.0000 |
| `map_test`, 0.6 | off | 86.46 | 1.200 | 9.160 | 22.179 | 22.531 | 0.149 | 0.246 | 0.0000 |
| `map_test`, 0.6 | on | 86.49 | 1.199 | 9.169 | 22.202 | 22.550 | 0.148 | 0.256 | 0.0000 |

No collisions in any run.

**The defect is real for one QP step.** On a wobbly circle with no active bounds, the integral of kappa^2 starts at 0.4933. One step reaches 0.5072 with the flag off, which is worse than doing nothing, as a mirrored wobble would be. With the flag on it reaches 0.3854.

**It barely matters after 20 IQP iterations.** The fix is at best level and slightly worse on the lines: integral kappa^2 is up by 0.01% to 0.14%, estimated lap by 0 to 0.031 s and simulated lap by 0 to 0.037 s. The likely reason is that the IQP stops where alpha is near zero, and at alpha = 0 the two objectives agree on which constraints push: scaling `f` by 2 does not change its direction. That is my explanation, and the data fit it (`max|alpha|` at iteration 20 is at most 0.0091 m on both settings) but it is not a proof. The fix does converge tighter (on `f`, 0.0091 m down to 0.0002 m at iteration 20), but with `iqp_iters_min` at 20 that buys nothing.

**Recommendation: leave it off.** It corrects the mathematics but has no measured benefit on these maps, and it would stop the committed lines being reproducible. Two maps, no scan noise and no real car are limited evidence.

### Which `safety_width` for `map_test`

**0.6 looks intended for this map, though nothing records it and the yaml says 1.0.** The evidence:

- **The geometry forces it.** The track is 1.152 m wide at its narrowest and 1.29 m on average (`f`: 2.23 and 2.81). A width of 1.0 leaves the line at most about 0.076 m to move either way at the narrowest point, and 1.2 is infeasible.
- **History shows a deliberate change of result.** The 2026-06-26 commit `0d91727` has exactly the 1.0 result (885 waypoints, 23.6978 s). The later 2026-07-05 regeneration `5a47cc0` has the 0.6 result (866 waypoints, 22.1794 s). In that same commit, `f` was regenerated with 1.0.
- **The sector files belong to the 0.6 line.** `speed_scaling.yaml` and `ot_sectors.yaml`, re-sliced in that commit, end at index 866. A 1.0 line has 885 waypoints, so its last 19 would fall outside those sectors.
- **It drives.** At 0.6, simulated laps are 22.53 s against 24.14 s at 1.0, with no collision. The clearance is 0.246 m at 0.6 against 0.468 m at 1.0. The car's half width is 0.10 to 0.15 m depending on the config, so 0.6 leaves about 0.1 m on the real car, and that is the cost.

**What I can't tell:** no commit message or config mentions 0.6, and `global_planner_params.yaml` has said 1.0 since its first commit. It may have been a local edit that was never committed. Whoever made the map can settle this. If 0.6 is right, the width needs to be recorded per map, because regenerating `map_test` from the current yaml gives a different line and breaks the sector files' indices.

### Not fixed

- **Lap choice on maps with a pillar** (see above), because it needs a decision about how to identify the lap.
- **The other bugs in section 5**, which were not requested. Bug 5 is the one exception, included in `fix_watershed_fallback` as you asked (`:1120`).
- **The simulated results use the Rust controller with no noise.** Nothing here has run on a real car.
