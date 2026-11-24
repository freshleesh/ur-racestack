# Graph-based / optimization-based 2D lidar SLAM used as localization (Cartographer, slam_toolbox/Karto, sliding-window pose graphs)

Researcher notes, compiled 2026-11-11. Primary sources read this session: Hess et al. ICRA 2016 (full text), Cartographer docs (algo walkthrough, tuning), Cartographer default Lua configs and C++ source (master branch), slam_toolbox README + JOSS 2021 paper (full text) + localization yaml, Lim et al. 2024 (SynPF vs Cartographer, full text), ForzaETH Race Stack paper (Baumann et al. 2024, full text), Merfels & Stachniss IROS 2016 (full text).
Not read this session (only named in gaps): Konolige et al. 2010 SPA full text, open_karto source, GTSAM IncrementalFixedLagSmoother docs. My fetches of those pages failed. Claims about them are marked as gaps or inferences.

## Q1. Estimator structure: local SLAM front end, pose graph, how constraints to the frozen map form, optimization frequency

### Takeaway
Cartographer has two parts. The local SLAM front end matches each scan to a small, recent submap with Ceres. The global back end runs Sparse Pose Adjustment (SPA) over submap and scan poses. In pure localization, the prior map is a FROZEN trajectory: new scans get constraints to its submaps through a sampled branch-and-bound search, and a trimmer keeps only the last few submaps of the live trajectory. slam_toolbox localization does the same thing with Karto: it loads the serialized pose graph, adds current scans as nodes with constraints to the old graph, and expires them out of a rolling buffer ("elastic pose-graph").

### Cited Findings
**Cartographer: front end and back end**
- Local SLAM inserts each scan into the current submap at the best estimated pose. Matching is against a recent submap only, so error accumulates slowly. Loop closure fixes this by optimizing poses in the background; once a submap is finished, scans are matched against it for loop closure. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- The back end follows SPA [Konolige 2010]. It optimizes all submap poses Ξm and scan poses Ξs with Ceres, "once every few seconds." Constraints are relative poses ξij with covariance Σij, and a loss ρ (e.g. Huber) handles outliers. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Deutsches Museum run: the graph had 11,456 nodes and 35,300 edges. SPA runs each time a few nodes are added; a typical solve takes about 3 iterations and about 0.3 s. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)

**Cartographer defaults that matter for localization**
- Default `POSE_GRAPH` values:
  - `optimize_every_n_nodes = 90`
  - `constraint_builder.sampling_ratio = 0.3`
  - `max_constraint_distance = 15`
  - `min_score = 0.55`
  - `global_localization_min_score = 0.6`
  - `global_sampling_ratio = 0.003`
  - `global_constraint_search_after_n_seconds = 10`
  - `huber_scale = 1e1`
  - `optimization_problem.ceres max_num_iterations = 50`, `num_threads = 7`
  - `max_num_final_iterations = 200`

  — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)
- Constraint selection in source (`ComputeConstraint`):
  - A node gets a *local* search, `MaybeAddConstraint` with an initial relative pose, if it is on the same trajectory as the submap, or if less than `global_constraint_search_after_n_seconds` have passed since the two trajectories were last connected.
  - Otherwise a FixedRatioSampler with `global_sampling_ratio` decides whether to try a *global* search, `MaybeAddGlobalConstraint`, which takes no initial pose.

  — [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- Optimization runs when `num_nodes_since_last_loop_closure_ > optimize_every_n_nodes`. Work items are drained on a thread pool, and `RunOptimization()` calls Solve without holding the mutex, so the foreground is not blocked. — [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- `FreezeTrajectory` connects frozen trajectories to each other, with state `TrajectoryState::FROZEN`. — [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- Pure localization trimmer:
  - The old boolean `pure_localization` is deprecated. When set, it adds `PureLocalizationTrimmer(trajectory_id, 3 /* max_submaps_to_keep */)`.
  - The new option `pure_localization_trimmer { max_submaps_to_keep }` sets the count explicitly.
  - Trimming a submap also removes the nodes that belong only to it (`TrimmingHandle::TrimSubmap`).

  — [map_builder.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/map_builder.cc); [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- Official pure localization tuning advice:
  - Strongly decrease `optimize_every_n_nodes` to get frequent results.
  - Strongly decrease `global_sampling_ratio` and `constraint_builder.sampling_ratio`, because localization creates many inter-trajectory constraints.
  - `submaps.resolution` should match the `.pbstream`; other resolutions are untested.

  — [Cartographer tuning](https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html)
- `optimize_every_n_nodes = 0` disables global SLAM, which the docs recommend while tuning local SLAM. — [Cartographer algo walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)

**slam_toolbox (Karto-based)**
- Three modes: synchronous mapping, asynchronous mapping, and pure localization.
  - Async processes a new measurement only after the previous one finishes and the update criteria are met. It "will never lag behind real-time," but it may drop measurements.
  - Pure localization uses a rolling buffer of current-session scans matched against the original session's measurements and pose graph. Current scans are added to the pose graph as new nodes and constraints, then "expire" and are removed, which reverts the graph for that region ("elastic pose-graph deformation").

  — [Macenski & Jambrecic, JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- More from the JOSS paper:
  - With no prior session, localization mode works as lidar odometry against its local buffer, "scal[ing] to infinite sized spaces."
  - Changes to OpenKarto: matching restructured for a 10x speed-up and multithreading; SBA replaced by Ceres; the optimizer became a runtime plugin; K-D tree search added.

  — [Macenski & Jambrecic, JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- From the README:
  - Localization mode refines the pose at startup by matching the first scan against the local area. It accepts `/initialpose` and the RViz 2D Pose Estimate.
  - The author warns that elastic localization "needs substantial tuning and high-quality odometry."
  - Buffer size is set by `scan_buffer_size`; removal distance by `scan_buffer_maximum_scan_distance`.
  - Default solver is Ceres (`SPARSE_NORMAL_CHOLESKY`, LM). SPA and G2O plugins exist but are called unsupported.

  — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox)

**Sliding-window chain pose graph (Merfels & Stachniss, IROS 2016)**
- Fuses N odometry sources and M global pose sources (e.g. a lidar-to-map matcher) as a sliding-window pose graph with a chain structure. Marginalization creates no fill-in. The oldest nodes are marginalized into a prior node, since dropping them outright amounts to conditioning and causes overconfidence. Increasing the window scales the method from filter-like to batch. — [Merfels & Stachniss 2016](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/merfels16iros.pdf)
- Real car (Audi A6), 16 km route:
  - M = 1000 hidden nodes at Δt = 25 ms, i.e. a 25 s window.
  - Runs at about 20 Hz on one laptop core, with pose latency of 10 ms or less.
  - RMS position error 0.38 m, heading 1.16°. The inputs had RMS errors of 1.06 m, 1.23 m and 0.28 m, and were non-white and biased.
  - The method is O(n) in window size.

  — [Merfels & Stachniss 2016](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/merfels16iros.pdf)

### Inferences
- In Cartographer pure localization, the frozen map's submaps act as fixed landmarks. The live trajectory is anchored to them only through the sampled global and local constraints, so between optimizations the published pose is local-SLAM pose times the last solved map-to-trajectory transform. With the defaults (90 nodes, plus a 0.2 m / 1° motion filter), that correction could update only every ~18 m of straight driving. This is why the docs say to "strongly decrease" `optimize_every_n_nodes`.
- slam_toolbox localization is structurally closer to a "local graph plus prior-map constraints" design. Raw scans are kept, not submaps, and new nodes are linked to old nodes through Karto loop-closure matching.
- The Merfels chain graph is a clean template for a Rust design. Odometry and IMU become between-factors, and a scan-to-prior-map matcher becomes unary "global pose" factors. A fixed-lag window with prior-node marginalization would replace both the Cartographer extrapolator and a filter.

### Gaps
- I did not read GTSAM's IncrementalFixedLagSmoother or iSAM2 docs this session; the fetch failed. Its API details (smootherLag, timestamps, marginal covariance via `calculateEstimate` and `marginalCovariance`) are not verified here.
- I found no published, maintained open-source "2D lidar + odometry + IMU factor-graph localizer against a prior occupancy map" with benchmark numbers. The Fuentes-Pacheco survey was not retrieved.

## Q2. Motion and odometry inputs (velocity vs. pose increments, IMU, gravity, extrapolator vs. graph factors)

### Takeaway
In Cartographer, odometry and IMU enter in two places. They feed the pose extrapolator, which gives the scan-match prior. They are also odometry residuals in the global SPA (`odometry_translation_weight` and `odometry_rotation_weight` = 1e5). In 2D the IMU is optional (`use_imu_data`, default true) and is used for gravity and rotation. The ForzaETH racing team set the odometry weights in the global problem to 0 and pre-filtered odometry with IMU in an EKF.

### Cited Findings
- The pose extrapolator uses non-range sensors (odometry, IMU) to predict the pose for scan insertion. `use_imu_data` is optional in 2D and required in 3D. `imu_gravity_time_constant` sets the gravity filtering window. — [Cartographer algo walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)
- 2D trajectory builder defaults:
  - `use_imu_data = true`
  - `pose_extrapolator.use_imu_based = false`: the constant-velocity extrapolator is the default, with `imu_gravity_time_constant = 10`, `pose_queue_duration = 0.001`.
  - The imu_based option exists, with weights for pose, IMU accel and rotation, and odometry, and `pose_queue_duration = 5`.
  - `motion_filter`: `max_time_seconds = 5`, `max_distance_meters = 0.2`, `max_angle_radians = 1°`.

  — [trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua)
- Global optimization weights: `local_slam_pose_translation/rotation_weight = 1e5`, `odometry_translation/rotation_weight = 1e5`, `acceleration_weight = 1.1e2`, `rotation_weight = 1.6e4` (IMU terms), `fixed_frame_pose_*` for GPS-like inputs. — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)
- Hess 2016: scan matching is local and needs good initial estimates. An IMU that measures angular velocity can estimate θ between scan matches. Without an IMU, a higher scan-match rate or pixel-accurate matching can substitute. On unstable platforms the IMU estimates the orientation of gravity. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- ForzaETH stack, F1TENTH with VESC:
  - VESC ERPM odometry plus commanded steering is fused with IMU in an "Odom Filter" (robot_localization EKF) before localization. Lim et al. 2024 found that "later localization modules are significantly sensitive to the accuracy of the odometry prior."
  - Tuned Cartographer parameters: `optimization_problem.odometry_rotation_weight = 0`, `odometry_translation_weight = 0`, `ceres_scan_matcher.rotation_weight = 8`, `translation_weight = 5`.
  - EKF VESC covariances: x, y, ψ = 0.25, 0.5, 0.4; vx, vy, vyaw = 0.02, 0.05, 0.0.

  — [Baumann et al. 2024, ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- slam_toolbox gets odometry through TF (`odom_frame`, `base_frame`, `transform_timeout = 0.2`). Its update gating is `minimum_travel_distance = 0.5`, `minimum_travel_heading = 0.5`, `minimum_time_interval = 0.5` (values from the repo's localization yaml). It has no IMU input; IMU must be fused upstream into odom. — [mapper_params_localization.yaml](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/config/mapper_params_localization.yaml)

### Inferences
- Even with zero odometry weight in the global graph, Cartographer still depends on odometry through the extrapolator prior and the Ceres scan matcher's `translation_weight`/`rotation_weight` pull toward that prior. This explains the wheel-slip failures in Q7.
- slam_toolbox gates updates at 0.5 m of travel. At 8 m/s that is about 16 graph updates per second, but only about 1 in 2.5 lidar scans at 40 Hz is used. Between updates, the map→odom correction is held constant and odometry carries the pose.

### Gaps
- Exactly how the ROS wrapper turns odometry messages into extrapolator inputs (pose differencing vs. twist) was not verified from source this session.

## Q3. Observation model (scan-to-submap, correlative + nonlinear refinement, Karto correlative matcher)

### Takeaway
Cartographer local SLAM uses Ceres nonlinear least squares on a bicubic-interpolated probability grid. An optional real-time correlative matcher (RTCSM) can seed it. Loop and localization constraints use pixel-accurate branch-and-bound (BBS) followed by Ceres refinement. Karto/slam_toolbox uses a coarse-to-fine correlative grid search with a smeared response, which yields a response score and covariance.

### Cited Findings
- Scan matcher: minimize Σk (1 − Msmooth(Tξ hk))², where Msmooth is bicubic interpolation of the submap probability grid. This gives sub-cell precision but needs a good initial guess. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- RTCSM (`use_online_correlative_scan_matching`, default false; window 0.1 m / 20°) is "expensive" and can override other sensors' prior. Ceres scan matcher defaults: `occupied_space_weight = 1`, `translation_weight = 10`, `rotation_weight = 40`, `max_num_iterations = 20`. — [trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua); [algo walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html)
- Constraint-builder Ceres refinement defaults: `occupied_space_weight = 20`, `translation_weight = 10`, `rotation_weight = 1`. Constraint weights: `loop_closure_translation_weight = 1.1e4`, `loop_closure_rotation_weight = 1e5`, `matcher_translation_weight = 5e2`, `matcher_rotation_weight = 1.6e3`. — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)
- slam_toolbox (Karto) matcher parameters:
  - `correlation_search_space_dimension = 0.5`, `resolution = 0.01`, `smear_deviation = 0.1`
  - Loop search: `loop_search_space_dimension = 8.0`, `resolution = 0.05`, `smear = 0.03`, `loop_search_maximum_distance = 3.0`
  - `coarse_search_angle_offset = 0.349`, `coarse_angle_resolution = 0.0349`, `fine_search_angle_offset = 0.00349`
  - `distance_variance_penalty = 0.5`, `angle_variance_penalty = 1.0`
  - `link_match_minimum_response_fine = 0.1`, `loop_match_minimum_response_coarse = 0.35`, `loop_match_minimum_response_fine = 0.45`, `loop_match_maximum_variance_coarse = 3.0`

  — [mapper_params_localization.yaml](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/config/mapper_params_localization.yaml)

### Inferences
- `loop_match_maximum_variance_coarse` shows that the Karto matcher computes a covariance from the correlation response surface and gates on it. That covariance becomes the edge information in the graph. Cartographer's front end uses fixed weights instead.

### Gaps
- I did not verify the Karto covariance formula (response-weighted second moment over the search grid) from open_karto source this session.

## Q4. Map representation and serialization

### Takeaway
Cartographer stores submaps (5 cm probability grids by default, 90 scans each) plus trajectory nodes in a `.pbstream` protobuf. slam_toolbox stores the full raw scans plus the pose graph losslessly (`.posegraph` plus `.data`), which supports manual graph editing and map merging.

### Cited Findings
- Submap defaults: `num_range_data = 90`, `PROBABILITY_GRID`, `resolution = 0.05`, `hit_probability = 0.55`, `miss_probability = 0.49`. A TSDF option exists. — [trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua)
- Cartographer serialization stores "processed submaps only." slam_toolbox "saves the complete raw data and pose-graph rather than submaps," which enables manual pose-graph manipulation and kinematic map merging. — [Macenski & Jambrecic, JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- A March 2021 change altered the reference frame of stored scans in `.posegraph`. Old files need conversion or the `<distro>-devel-unfixed` branch. — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox)

### Inferences
- For a Rust design, storing raw scans plus node poses (the slam_toolbox approach) keeps the option to re-rasterize, re-optimize and do lifelong edits. Submap grids (the Cartographer approach) are cheaper to load and match against at 40 Hz.

### Gaps
- I did not inspect the exact `.pbstream` and `.posegraph` schemas.

## Q5. Global relocalization and kidnapping

### Takeaway
Cartographer's branch-and-bound correlative matcher finds the pixel-optimal match in a search window. Precomputed max-pooled grids give upper bounds. In localization, a "global" search across the whole frozen submap, with no initial pose, is attempted on a sampled fraction of nodes (`global_sampling_ratio = 0.003`) with a stricter score (0.6). slam_toolbox needs an initial pose (`map_start_pose` or `/initialpose`) and then refines it by matching.

### Cited Findings
- BBS solves ξ* = argmax over window W of Σ Mnearest(Tξ hk).
  - The angular step is chosen so points at max range move at most one pixel.
  - Search is DFS branch and bound over precomputed grids of increasing height, with up to 4 children per node.
  - A score threshold rejects bad matches, and Ceres refines the result.
  - Precomputed grids are preferred over halved-resolution grids because they give tighter bounds.

  — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Defaults: `fast_correlative_scan_matcher.linear_search_window = 7 m`, `angular_search_window = 30°`, `branch_and_bound_depth = 7`. — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)
- Global constraints (`MaybeAddGlobalConstraint`) take no initial relative pose and are gated by a FixedRatioSampler. — [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- Loop-closure precision (true positive means within 20 cm / 1°): Aces 98.1% (971 constraints), Intel 97.2% (5786), MIT Killian 93.4% (916), MIT CSAIL 94.1% (1857), Freiburg 79 99.8% (412), Freiburg hospital 77.3% (554). Huber loss is credited for robustness to false positives, which appear in "locally symmetric environments, such as office cubicles." — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- slam_toolbox localization: `map_start_pose` or `/initialpose`; it matches the first scan locally to refine. — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox); [localization yaml](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/config/mapper_params_localization.yaml)

### Inferences
- On self-similar race tracks, false positives are the main risk for a global BBS. Precision fell to 77% on the Freiburg hospital set with a low min_score. Gating global matches by odometry consistency or a high score is advisable.

### Gaps
- I found no reported time-to-relocalize numbers for Cartographer or slam_toolbox kidnapping on F1TENTH tracks.

## Q6. Behaviour when the map changes (local mapping tolerance, lifelong, node removal, dynamics)

### Takeaway
Both systems tolerate change in a similar way. The live local submaps or rolling buffer include new structure, so scan-to-local matching keeps working while the frozen map is never altered. Only slam_toolbox has a (highly experimental) lifelong mode that removes stale nodes. Cartographer's OverlappingSubmapsTrimmer is commented out in the defaults.

### Cited Findings
- slam_toolbox's rolling buffer "allows changes in the environment to be embraced to increase localization quality based on new features or moved objects." Pure localization "cannot be used to persist changes." — [Macenski & Jambrecic, JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- Lifelong mapping loads a saved graph, keeps mapping and removes outdated information. The node-removing variant is "highly experimental." Node decay to bound computation was "planned but not yet implemented," and the author suggests running the non-full lifelong mode in the cloud. — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox)
- Cartographer `overlapping_submaps_trimmer_2d` (`fresh_submaps_count`, `min_covered_area`, `min_added_submaps_count`) is present but commented out in defaults. The pure-localization trimmer drops old live submaps. — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua); [pose_graph_2d.cc](https://raw.githubusercontent.com/cartographer-project/cartographer/master/cartographer/mapping/internal/2d/pose_graph_2d.cc)
- The slam_toolbox paper (citing Cole & Newman 2006) says lidar SLAM can localize accurately with dynamic obstacles and changing environments. That is a general claim, not a measured result. — [JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)

### Inferences
- For maps that change between sessions, the useful property is the local front end: 3 submaps in Cartographer, a scan buffer in slam_toolbox. It tracks even when global constraints fail the score threshold. However, if global constraints are rejected for long stretches, the pose drifts like lidar odometry.

### Gaps
- I found no quantitative study of localization accuracy against the fraction of map changed for either system.

## Q7. Computational cost, latency, rate; high-speed and racing results (F1TENTH)

### Takeaway
On an Intel i5-10210U NUC, ForzaETH ran Cartographer pure localization at about 200 Hz output, against about 50 Hz for their particle filter. State-estimation latency was about 5 ms, but the whole stack used 30–50% more CPU than with the PF. Cartographer was more accurate with good grip (5.35 cm RMSE against motion capture; 6.86 cm lateral error) but failed badly under wheel slip. slam_toolbox is used in F1TENTH mainly for mapping, not race localization.

### Cited Findings
- Lim et al. 2024: 10 laps per condition at equal speed scaling, Intel NUC i5-10210U, no GPU.

  | Method | Odometry | Lap time (s) | Lateral error μ (cm) | σ (cm) | Scan alignment | CPU load avg |
  |---|---|---|---|---|---|---|
  | Cartographer | high quality | 9.167 | 6.864 | 0.264 | 69.4% | 4.2 |
  | Cartographer | low quality (taped tires, friction 26 N → 19 N) | 9.428 | 11.432 | 1.134 | 61.7% | |
  | SynPF | high quality | 9.184 | 8.223 | 0.406 | 80.6% | 2.17 |
  | SynPF | low quality | 9.280 | 7.686 | 1.179 | 79.9% | |

  Cartographer's lateral error rose 67% (scan alignment −11.0%); SynPF changed by only 6.9%. SynPF latency was 1.25 ms. — [Lim et al. 2024, "Robustness Evaluation of Localization Techniques for Autonomous Racing"](https://arxiv.org/pdf/2401.07658)
- ForzaETH Race Stack (2024):
  - Cartographer is used for mapping in free practice and runs "localization-only mode" at race time, "with lower latency and compute usage."
  - It is preferred under nominal conditions for its "smoother pose and the higher operational frequency (200 Hz versus 50 Hz for SynPF)."
  - Under wheel spin, Cartographer placed the car mid-track while it had actually crashed into the barrier (a "catastrophic failure case").
  - SynPF uses 30–50% less CPU.

  — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)
- Motion capture (6 Vicon cameras, 4×4 m, 1 min run): positional RMSE was 0.0535 m for Cartographer and 0.1998 m for SynPF; velocity RMSE 0.197 against 0.189 m/s. — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)
- Compute (Time-Trials, i5-10210U):
  - State-estimation latency: SLAM mean 5.03 ms (σ 1.92), PF 4.38 ms (σ 0.54).
  - Maximum average stack latency was 7.5 ms with Cartographer.
  - Total stack CPU: 268% with Cartographer, 169% with the PF (of 800%). State estimation was 67.5% of stack CPU with Cartographer and 55.3% with the PF.

  — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)
- F1TENTH survey: slam_toolbox (graph SLAM) is commonly used for map building, and the Walsh et al. particle filter is the standard localization method. — [Unifying F1TENTH Autonomous Racing survey, 2024](https://arxiv.org/html/2402.18558v1)
- Cartographer offline SLAM (Deutsches Museum): 1,913 s of data and 2,253 m, Xeon E5-1650 at 3.2 GHz. It used 1,018 s CPU and up to 2.2 GB RAM, with 4 background threads. Wall clock was 360 s, which is 5.3× real time. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Cartographer wall clock vs. data duration:

  | Dataset | Data duration (s) | Wall clock (s) |
  |---|---|---|
  | Aces | 1366 | 41 |
  | Intel | 2691 | 179 |
  | MIT Killian | 7678 | 190 |
  | MIT CSAIL | 424 | 35 |
  | Freiburg 79 | 1061 | 62 |
  | Freiburg hospital | 4820 | 10 |

  The parameters were not tuned for CPU. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- slam_toolbox mapping throughput, on a "low-power 7th-gen i7":
  - 5×+ real time up to about 30,000 sq ft
  - 3× real time up to about 60,000 sq ft
  - largest synchronous map about 200,000 sq ft

  The JOSS paper reports real-time mapping of 24,000 m² (250,000 ft²). — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox); [JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- Cartographer docs define "low latency" as an optimized local pose arriving within about 1 s of sensor input with no global optimization backlog. The latency checklist: lower `optimize_every_n_nodes`, add `num_background_threads`, lower the sampling ratios, raise `min_score`, coarser voxels and resolution, fewer `num_range_data`, smaller search windows, and so on. — [Cartographer tuning](https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html)

### Inferences
- The 200 Hz Cartographer output is an extrapolated pose, driven by odometry and IMU between scan matches. Its smoothness depends on odometry quality, which is consistent with how it fails under slip. A Rust design should make odometry a robust factor (slip-aware, IMU yaw rate dominant) and not a hard prior.
- At 8 m/s, a 40 Hz scan moves the car 0.2 m. This equals Cartographer's default `motion_filter.max_distance_meters`, so in practice every scan is inserted.

### Gaps
- I found no published F1TENTH results using slam_toolbox in localization mode at racing speeds.
- I did not obtain Cartographer per-scan local-SLAM timing on an embedded ARM (Jetson) from a primary source.

## Q8. Reported accuracy (Kümmerle 2009 relation benchmark)

### Takeaway
On the Kümmerle et al. relation-based metric, Cartographer roughly matches Graph Mapping: better on Aces, MIT Killian, Freiburg 79 and Freiburg hospital, mixed on Intel, and clearly worse on MIT CSAIL. Absolute translational errors are 2–5 cm on most datasets.

### Cited Findings
- Absolute translational error (m), Cartographer vs. Graph Mapping (GM, from Kümmerle 2009):

  | Dataset | Cartographer | GM |
  |---|---|---|
  | Aces | 0.0375 ± 0.0426 | 0.044 ± 0.044 |
  | Intel | 0.0229 ± 0.0239 | 0.031 ± 0.026 |
  | MIT Killian | 0.0395 ± 0.0488 | 0.050 ± 0.056 |
  | MIT CSAIL | 0.0319 ± 0.0363 | 0.004 ± 0.009 |
  | Freiburg 79 | 0.0452 ± 0.0354 | 0.056 ± 0.042 |
  | Freiburg hospital (local) | 0.1078 ± 0.1943 | 0.143 ± 0.180 |
  | Freiburg hospital (global) | 5.2242 ± 6.6230 | 11.6 ± 11.9 |

  Absolute rotational error (°), Cartographer vs. GM: Aces 0.373 vs 0.4; Intel 0.453 vs 1.3; Killian 0.352 vs 0.5; CSAIL 0.369 vs 0.05; Freiburg 79 0.538 vs 0.6; hospital local 0.747 vs 0.9; hospital global 3.341 vs 6.3. — [Hess et al. 2016, Table II](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Against Graph FLIRT (absolute translational, m): Intel 0.0229 vs 0.02; Freiburg 79 0.0452 vs 0.06; hospital local 0.1078 vs 0.18; hospital global 5.22 vs 8.3. — [Hess et al. 2016, Table III](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Neato Revo LDS (under $30, about 2 Hz): five measured line lengths of 4–15 m were off by −0.01 to +0.11 m (−0.2% to +0.8%). — [Hess et al. 2016, Table I](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Authors' caveat: parameters were adapted per dataset, so they may be fitted to the locations. "Tuning Cartographer is only required to match the algorithm to the sensor configuration and not to the specific surroundings." — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- F1TENTH: 5.35 cm RMSE against motion capture, and 6.86 cm average lateral error to the race line at full race speed (Q7). — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784); [Lim et al. 2024](https://arxiv.org/pdf/2401.07658)

### Inferences
- These numbers measure SLAM (mapping) accuracy, not localization against a frozen map. Localization accuracy on F1TENTH is only reported indirectly, through lateral error and motion capture over a small track.

### Gaps
- I found no Kümmerle-benchmark numbers for slam_toolbox or open_karto in a primary source this session.
- The speed in the Lim et al. runs is given only as "speed scaling," with no m/s figure in the text I extracted.

## Q9. Covariance output and quality

### Takeaway
Hess 2016 says constraint covariances can come from Ceres covariance estimation or from Olson's method. The shipped Cartographer instead uses fixed scalar weights and does not publish a pose covariance. slam_toolbox's Karto matcher computes a response-based covariance and exposes scale factors.

### Cited Findings
- "The covariance matrices Σij can be evaluated, for example, following the approach in [15] [Olson], or locally using the covariance estimation feature of Ceres." — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Shipped Cartographer constraints use scalar translation/rotation weights (e.g. `loop_closure_translation_weight = 1.1e4`), not per-match covariances. — [pose_graph.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/pose_graph.lua)
- slam_toolbox parameters: `position_covariance_scale = 1.0`, `yaw_covariance_scale = 1.0`. The variance gate is `loop_match_maximum_variance_coarse = 3.0`. — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox); [localization yaml](https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/config/mapper_params_localization.yaml)

### Inferences
- With fixed weights, Cartographer cannot represent degeneracy. A corridor-like straight gives the same information matrix as a feature-rich corner.

### Gaps
- That Cartographer exports no pose covariance on its ROS topic is widely reported (and stated in the assignment), but I did not confirm it from source this session.
- I found no study of how consistent Karto covariance is (NEES or similar).

## Q10. Degeneracy (corridors), motion distortion, high-speed behaviour

### Takeaway
Neither system has explicit degeneracy detection. Cartographer handles motion distortion through `num_accumulated_range_data` and per-point timing ("motion unwarping"). In racing, the dominant failure mode reported is odometry slip, not geometric degeneracy.

### Cited Findings
- A larger `num_accumulated_range_data` improves motion unwarping (default 1). — [algo walkthrough](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html); [trajectory_builder_2d.lua](https://raw.githubusercontent.com/cartographer-project/cartographer/master/configuration_files/trajectory_builder_2d.lua)
- Locally symmetric environments (cubicles) produce false loop closures, which Huber loss mitigates. — [Hess et al. 2016](https://static.googleusercontent.com/media/research.google.com/en//pubs/archive/45466.pdf)
- Wheel-slip failure in racing: ForzaETH Fig. 6/7. — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)

### Inferences
- On a straight race-track section, scan-to-submap matching is weakly constrained along the track. Cartographer then falls back on the odometry prior through `translation_weight`. That is the same direction in which wheel slip is largest, which plausibly compounds the failure.

### Gaps
- I did not verify the Cartographer ROS `num_subdivisions_per_laser_scan` default or its exact mechanism from source this session. It is a cartographer_ros option that splits a scan into time-stamped sub-scans for unwarping.
- I found no degeneracy-aware 2D Cartographer or slam_toolbox fork with published results.

## Q11. Tuning parameters and difficulty

### Takeaway
Both are heavily parameterized. Cartographer's 2D defaults have more than 60 numeric parameters across `trajectory_builder_2d.lua` and `pose_graph.lua`, and slam_toolbox's localization yaml has about 45. In practice, the racing team found only four Cartographer weights worth tuning.

### Cited Findings
- ForzaETH tuned only four Cartographer parameters, to minimize lap time: odometry rotation and translation weights (0, 0) and Ceres scan matcher rotation and translation weights (8, 5). — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)
- The official tuning walkthrough tries `translation_weight` 1e3 (broken), 2e2 (improved) and 1e2 (no slip on another bag), plus `rotation_weight = 4e2`. Its advice: "always try to tune for a platform, not a particular bag." — [Cartographer tuning](https://google-cartographer-ros.readthedocs.io/en/latest/tuning.html)
- slam_toolbox's author: elastic localization "needs substantial tuning and high-quality odometry." — [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox)
- The JOSS paper criticizes Cartographer: "unusual complexity makes it challenging to modify or resolve seemingly simple issues," and it "fails to build suitable maps … without exceptional odometry" (this is a competitor's opinion). — [JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)

### Inferences
- The user's target is physical parameters plus at most 3 knobs. That fits a design where the scan-match information comes from the matcher (a Hessian or response covariance), not from hand-set weights, and where odometry and IMU noise come from sensor specs.

### Gaps
- I found no systematic sensitivity study for either system's parameters.

## Q12. Open-source availability, license, maintenance (as of 2026)

### Takeaway
Cartographer is Apache-2.0 and officially unmaintained. slam_toolbox is LGPL-2.1 and the maintained ROS 2 default SLAM. Karto/open_karto is the basis of slam_toolbox. GMapping is relevant only as an RBPF baseline.

### Cited Findings
- [cartographer-project/cartographer](https://github.com/cartographer-project/cartographer):
  - License Apache-2.0, about 8.0k stars, 228 open issues, no GitHub releases listed.
  - README: "Cartographer is no longer actively maintained." Critical PRs may occasionally be merged, but there is no new development or issue response.
  - The ROS forks have limited maintenance.

  — [GitHub](https://github.com/cartographer-project/cartographer)
- slam_toolbox:
  - License LGPL-2.1, at [SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox). "Available in every current ROS distribution."
  - Selected as the default SLAM in ROS 2, replacing GMapping, and integrated with Nav2.
  - Used by Simbe Tally, TurtleBot3, PAL ARI, Rover Robotics and others.

  — [JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf); [README](https://github.com/SteveMacenski/slam_toolbox)
- The JOSS paper says GMapping "is not well suited for large spaces and fails to accurately close loops at an industrial scale," and that filter-based approaches "cannot be easily reinitialized across multiple sessions." — [JOSS 2021](https://joss.theoj.org/papers/10.21105/joss.02783.pdf)
- ForzaETH's race stack, which integrates Cartographer and SynPF, is open source. — [Baumann et al. 2024](https://arxiv.org/pdf/2403.11784)

### Inferences
- An LGPL dependency (slam_toolbox/Karto) is awkward for a Rust re-implementation that wants a permissive license. Cartographer's Apache-2.0 algorithms (BBS, Ceres scan matching, SPA) can be re-implemented freely.

### Gaps
- I did not verify the 2026 commit activity dates for slam_toolbox or the cartographer_ros forks this session.
- I did not verify open_karto's license or status this session.
- GMapping details (Grisetti 2007, an RBPF with improved proposal) are mentioned only as cited in JOSS. No GMapping numbers were collected here.
- LiDAR-inertial methods adapted to 2D (e.g. FAST-LIO-style 2D variants) were not researched this session because of the tool-call budget.
