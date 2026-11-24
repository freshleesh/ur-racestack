# Robustness of 2D Lidar Localization to Changing Maps and High-Speed Small-Scale Racing

Scope: (A) lifelong / changing-environment 2D lidar localization; (B) localization for F1TENTH-class racing (1:10, ~40 Hz Hokuyo, VESC ERPM odometry, IMU, up to ~8 m/s). Research date 2026-11-11. Several primary PDFs were read in full text (Lim et al. 2024, ForzaETH Race Stack JFR, Sun et al. IROS 2016, Vega-Torres et al. 2023, Dominguez et al. 2020). Others are cited at abstract/metadata level only, and this is flagged where it applies.

## A1. Which methods explicitly handle map change?

### Takeaway
Changing-environment methods fall into four families. (1) Outlier rejection on a static map: the distance filter and the beam model's "short" term. (2) Per-cell dynamic map models: HMM grids (Meyer-Delius, Tipaldi), multi-timescale samples (Biber & Duckett) and spectral/periodic models (FreMEn). (3) Dual-map, or static-map plus short-term-map, localization (DT-NDT-MCL; Sun et al.). (4) Pose-graph localization with a local front end (Cartographer pure localization, slam_toolbox localization and lifelong mode). Only families 2 and 3 model change explicitly. Family 4 gets robustness implicitly by matching against recent scans or submaps. Open-source availability is poor for families 2 and 3.

### Cited Findings
**Outlier rejection on static maps**
- Fox et al.'s distance filter removes scan readings that are shorter than the expected value, because those readings are caused by unmodeled objects. It is the standard way to treat short-lived dynamics as outliers. — [Sun, Geißer, Nebel, IROS 2016 (related work)](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- Sun et al. state that a distance filter "is not sufficient" when changes occur irregularly and persist for long periods. — [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- SynPF's sensor model uses beam-model mixture weights z_hit, z_short, z_max, z_rand plus sigma_hit and lambda_short. The README advises lowering max_range and raising z_max when black (lidar-absorbing) tubes cause problems. — [ForzaETH/particle_filter README](https://github.com/ForzaETH/particle_filter)

**Per-cell dynamic map models**
- Tipaldi, Meyer-Delius & Burgard, "Lifelong localization in changing environments," IJRR 32(14), 2013 (DOI 10.1177/0278364913502830). It combines a Rao-Blackwellized particle filter with a hidden Markov model per grid cell (a dynamic occupancy grid). In real-robot experiments it adapted to changes and outperformed MCL. I only accessed the abstract and second-hand descriptions. — [Crossref record](https://api.crossref.org/works/10.1177%2F0278364913502830); description in [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- Sun et al. summarize Tipaldi et al. as follows. Each particle carries its own HMM map, and map size is reduced using HMM properties. Because global localization needs thousands of particles, memory management "still plays a key role." Tipaldi et al. also showed that running SLAM permanently with loop closure yields "highly inconsistent" maps and wrong trajectories in changing environments. The algorithm was "not openly available" as of 2016. — [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- Meyer-Delius, Beinhofer & Burgard introduced the occupancy-grid-with-HMM-per-cell model ("Occupancy grid models for robot mapping in changing environments"). It needs a per-cell state-transition probability. — cited as [9] in [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- Biber & Duckett, "Experimental analysis of sample-based maps for long-term SLAM," IJRR 28(1):20–33, 2009. The environment is represented at 5 timescales simultaneously. Older samples fade at timescale-dependent rates, and robust statistics are used to interpret the samples. The paper reports a five-week experiment on a real service robot. Abstract level only; no per-timescale numbers retrieved. — [Lincoln repository](https://repository.lincoln.ac.uk/articles/journal_contribution/Experimental_analysis_of_sample-based_maps_for_long-term_SLAM/24345547); [SFB/TR8 record](https://sfbtr8.spatial-cognition.de/aigaion/index.php/publications/show/930.html)
- Krajník, Pulido Fentanes, Santos & Duckett, "FreMEn," IEEE T-RO 2017. Each cell's state probability is modeled as a function of time using harmonic (frequency) components. It has been applied to occupancy grids, topological maps and landmark maps. Reported results: improved localization in changing environments when applied to visual-feature visibility, and compression up to 1:100000 for timescales over three months (FrOctoMap). — [FreMEn GitHub](https://www.github.com/gestom/fremen); [dblp T-RO 2017](https://dblp.org/rec/journals/trob/KrajnikFSD17)

**Static map plus short-term map**
- Valencia, Saarinen, Andreasson, Vallvé, Andrade-Cetto & Lilienthal, "Localization in highly dynamic environments using dual-timescale NDT-MCL," ICRA 2014, pp. 3956–3962. A particle filter tracks the pose against both an a-priori static map and a continuously updated short-term NDT occupancy map, choosing the better timescale locally. It matches NDT-MCL in static scenes and is "superior" in dynamic ones, outperforming the compared algorithms (NDT-MCL and common SLAM) in accuracy on all 3 datasets, which had increasing levels of dynamics. Real-time. Abstract level only. — [IRI/UPC record](https://www.iri.upc.edu/publications/show/1499); [dblp](https://dblp.org/rec/conf/icra/ValenciaSAVAL14)
- Sun, Geißer & Nebel, "Towards Effective Localization in Dynamic Environments," IROS 2016. The method combines a PF, a distance filter, and scan matching (Olson multi-resolution) for pose refinement. It uses a single global map, not one per particle. The map is updated with an extended sensor model (hit/miss probabilities conditioned on previous and current cell state, learned by MAP-EM), and only when pose certainty exceeds a threshold of 60%. The authors note the trade-off: set the threshold too high and the map goes stale; set it too low and the map distorts from localization error. — [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
- Dominguez et al. (2020) compared three map-maintenance strategies: no update, update on every pass, and update on every pass while keeping hand-labeled "fixed structures" frozen. Updating everything led to slow drift and map blurring. Freezing fixed structures was stable. Numbers are in A2. — [Dominguez, Garcia, Frémont, Hamon, arXiv 2003.07726](https://arxiv.org/pdf/2003.07726)

**Graph/local-mapping localizers (implicit robustness)**
- slam_toolbox (Macenski & Jambrecic, JOSS 6(61):2783, 2021) offers synchronous and asynchronous mapping, a localization mode, multi-session mapping, and *prototype* lifelong and distributed mapping. According to the repo, localization mode loads a serialized pose graph and keeps a rolling buffer of recent scans in the graph. Node decay for "true lifelong" mapping is described as highly experimental or planned. — [JOSS paper](https://joss.theoj.org/papers/10.21105/joss.02783.pdf); [slam_toolbox repo mirror](https://github.com/j3soon/slam_toolbox)
- Cartographer pure localization runs SLAM against a loaded .pbstream state without building a new map. It is enabled with `TRAJECTORY_BUILDER.pure_localization_trimmer = { max_submaps_to_keep = 3 }`, so a small rolling set of new local submaps is kept and older ones are trimmed. The docs do not discuss changing environments. — [Cartographer ROS docs, "Going further"](https://google-cartographer-ros.readthedocs.io/en/latest/going_further.html)
- Vega-Torres et al. tested slam_toolbox's lifelong mapping mode and found that it "yields unwanted results, with a poor performance." slam_toolbox also offers no global-localization service. — [Vega-Torres, Braun, Borrmann, arXiv 2308.05443 (2023)](https://arxiv.org/pdf/2308.05443)

### Inferences
- For a race track, the persistent structure (walls, barriers) is mostly fixed between sessions. What changes is barrier placement, added or removed obstacles, and people or cars near the track. This matches the "fixed structure plus changeable rest" setting where Dominguez's frozen-structure masking and Sun's certainty-gated updates worked. HMM or FreMEn per-cell models seem over-engineered for between-session changes when only a few sessions exist.
- None of the explicit-change methods (Tipaldi, Sun, DT-NDT-MCL, FreMEn) appear to have maintained ROS 2 implementations suitable for a race car. This leaves an implementation gap: for example, a PF with a short-term-map term, written in Rust.

### Gaps
- I did not retrieve full-text numbers for Tipaldi 2013, Meyer-Delius 2012, Biber & Duckett 2009 or DT-NDT-MCL 2014; only abstract-level claims are reported here.
- I found no published evaluation of Cartographer's pure_localization_trimmer or slam_toolbox's localization rolling buffer on how they cope with map change, beyond Vega-Torres et al. (simulation).

## A2. Empirical evidence: static-map filters vs local-mapping/graph approaches when the environment differs from the map

### Takeaway
The hypothesis "static-map PFs are fragile under map change; graph SLAM with a local mapping front end is more robust" is **partly supported but not cleanly**. The strongest direct comparison (Vega-Torres 2023) is *simulation-only* and from one group. It shows AMCL error rising about 4x under medium map mismatch while Cartographer held 4–7 cm. But Cartographer failed completely under heavy mismatch, where PF-style single-scan reasoning was more robust to ambiguity. Real-world evidence (Sun 2016, Dominguez 2020) shows that *static* maps fail and *map updating* fixes it. The decisive factor is map updating or short-term memory, not the "graph vs filter" estimator family per se. A PF with a distance filter and map updates (Sun's DL) went 10/10 where AMCL went 0/10.

### Cited Findings
**Vega-Torres, Braun & Borrmann (TUM), arXiv 2308.05443, 2023.** Simulated office (BIM-derived map), 2D lidar + IMU + wheel odometry simulated. 30 runs per PF method. Translational RMSE (cm) per scenario: 1 = empty map/world, 2 = real furnished office (medium deviation), 3 = disaster scene (high deviation); suffix -2 = with dynamic agents. — [arXiv 2308.05443](https://arxiv.org/pdf/2308.05443)
  - AMCL: 1-1 8.49, 1-2 8.47, 2-1 33.68, 2-2 37.44, 3-1 63.04, 3-2 65.12
  - GMCL: 8.27, 7.86, 24.27, 52.38, 66.60, 126.91
  - SLAM Toolbox (localization): 3.69, 3.95, 28.69, 23.57, 37.84, 37.96
  - Cartographer (pure localization): 4.01, 3.96, 7.19, 4.11, failed, failed
  - The authors' explanation: PFs use only the latest observation, which gives "certain robustness" in high-ambiguity scenes (scenario 3) but large error under medium deviation. GBL methods exploit a recent history of observations and handle the real-world case better. In scenario 3, "the pure localization mode of Cartographer always found wrong data associations" (wrong constraints, then failure), even when given an approximate initial pose.
  - Global localization convergence (s): AMCL 57/42/–/80, GMCL 11/21/19/13, Cartographer 12/15/113/31 for 1-1/1-2/2-1/2-2. AMCL did not converge in 2-1, and no method converged in scenario 3.
  - Caveat: all results come from simulation, and the work shares an author group with its own follow-ups that repeat the claim (not independent).
- **Sun, Geißer & Nebel, IROS 2016 (real data).** Data come from two production halls (PH1 104×52 m, PH2 47×26 m) and a logistics center (LC 137×99 m), recorded with a SICK S300. Odometry was "generally very unreliable." There were 10 runs per scenario, and a run counts as a success if max translation error < 1.0 m and max angle error < 25°. Mean translation error (m) / success: — [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)
  - PH1: AMCL 1.791 / 0/10; AMCL+distance filter 0.138 / 10/10; DLsimple (map update, no DF/SM) 0.415 / 7/10; DL 0.126 / 10/10
  - PH2: AMCL 0.750 / 1/10; AMCL_DF 0.691 / 1/10; DLsimple 0.160 / 10/10; DL 0.165 / 10/10
  - LC: AMCL 10.107 / 0/10; AMCL_DF 6.891 / 0/10; DLsimple 3.144 / 0/10; DL 0.110 / 10/10
  - AMCL ran 1000 particles (equal-compute fairness), DL 500. The failure cause was particle deprivation leading to divergence. The distance filter alone sufficed only in the mildest scenario (PH1).
- **Dominguez et al., arXiv 2003.07726, 2020 (real data, but 3D lidar projected to 2D, car-scale).** A busy parking lot over 23 days: 540 m per test, 12.42 km total, RTK-GPS ground truth (1–3 cm σ). — [arXiv 2003.07726](https://arxiv.org/pdf/2003.07726)
  - No map update: comparable to the best case when the lot was empty like the initial map, but it "can fail badly" with errors off the chart when the lot was full, always in areas with few fixed structures visible.
  - Update on every pass: never lost, but σ grew from about 5→12 cm lateral and 5→10 cm longitudinal (about 0.33 and 0.24 cm per update), because the map blurred.
  - Update with frozen fixed structures: σ stable at about 5–6 cm over 23 days.
- **Sensors 2026 benchmark (Monte Carlo-assisted EKF odometry feeding SLAM Toolbox/Cartographer, two real robots).** Results were mixed. AMCL-assisted odometry progressively degraded SLAM Toolbox's structural consistency in a geometrically repetitive environment (attributed to AMCL scan jitter in repetitive corridors) but slightly improved it elsewhere. Search-snippet level only. — [Sensors 26(13):4264, PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC13364119/)
- **Racing counter-evidence (map unchanged, odometry degraded).** On F1TENTH, the graph-based localizer (Cartographer) was *less* robust than the PF (SynPF) when wheel odometry degraded through slip. Cartographer's lateral error rose 6.86→11.43 cm (+66.6%) while SynPF's went 8.22→7.69 cm. — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3). So the graph front end's robustness to *map* change comes with sensitivity to the *odometry prior*.

### Inferences
- A better-supported version of the hypothesis: "Localizers that keep only a static map and score single scans degrade when more than a modest fraction of beams hit unmapped structure. Adding short-term memory (local submaps, short-term maps or certainty-gated map updates) fixes most of this. Graph localizers get that memory for free, but inherit risks: wrong data association under heavy change, and dependence on the odometry prior."
- On a race track, the realistic map changes between sessions are mostly additive or subtractive objects near walls, with fixed walls dominating the scan. That is closer to Vega-Torres scenario 2 or Sun PH1/PH2 than to scenario 3 or LC. A PF with a distance filter / short-beam rejection plus a frozen-wall, certainty-gated local-map term is a plausible middle ground that keeps the PF's slip robustness.
- No study tested both "map change" and "slip at speed" together on the same platform. That is a clear research gap and directly relevant to the real-car goal.

### Gaps
- I found no real-world (non-simulated) head-to-head comparison of AMCL/MCL vs Cartographer vs slam_toolbox under a controlled map change with ground truth.
- I found no public dataset of a small-scale race track recorded across sessions with layout changes.

## B1. Published evaluations of localization for autonomous racing; what teams use and why

### Takeaway
In F1TENTH the particle filter (MIT/Walsh-Karaman lineage, RangeLibc ray casting) is the most common localizer. Cartographer or slam_toolbox is typically used to *build* the map. ForzaETH (multiple-time F1TENTH winners) ships both Cartographer pure localization and SynPF and picks per event by surface grip. Cartographer is more accurate and smoother on grippy floors (RMSE about 5 cm). SynPF survives wheel slip, where Cartographer can fail catastrophically. Full-scale teams (TUM in the IAC) found lidar localization added no benefit over dual RTK-GNSS on open-sky ovals, so full-scale lessons transfer mainly from GNSS-denied work (Roborace DevBot, Stahl et al. 2019).

### Cited Findings
**Lim, Ghignone, Baumann, Magno (ETH), "Robustness Evaluation of Localization Techniques for Autonomous Racing," DATE 2024, arXiv 2401.07658.** — [arXiv HTML](https://arxiv.org/html/2401.07658v3); [DATE PDF](https://past.date-conference.com/proceedings-archive/2024/DATA/6017_pdf_upload.pdf)
  - Platform: F1TENTH, up to 7.6 m/s. 10 laps per setting. Grip was measured by pulling the car laterally: 26 N nominal (HQ odometry) vs 19 N with tape on the tires (LQ, slippery).
  - Results (lap time s / lateral error to the race line cm / scan alignment %):
    - Cartographer HQ: 9.167 / 6.864 / 69.36
    - Cartographer LQ: 9.428 / 11.432 / 61.71
    - SynPF HQ: 9.184 / 8.223 / 80.60
    - SynPF LQ: 9.280 / 7.686 / 79.92
  - SynPF features: the TUM motion model, which limits lateral uncertainty at high speed. The diff-drive model "generates unrealistically high angular uncertainties at high speed," while at speed "the car's angular uncertainty is low, as the steering input cannot be large." SynPF also uses a "boxed" scan-line layout, with beams chosen so their intersections with a corridor-shaped track are uniformly spaced, pointing further down the track. Scan matching takes 1.25 ms on an Intel i5-10210U (no GPU) using RangeLibc LUT mode.
  - The paper does not report particle count, lidar rate, or whether the IMU was used. Global localization, self-similarity and map change are not discussed.
**ForzaETH Race Stack (Baumann et al., arXiv 2403.11784; Journal of Field Robotics).** — [arXiv PDF](https://arxiv.org/pdf/2403.11784)
  - Localization is done "in a pre-mapped racetrack." The map is built with Cartographer during free practice and is the same occupancy grid used for the race line.
  - At race time Cartographer runs in localization-only mode with the same parameters as for mapping. Tuned values: POSE_GRAPH odometry_translation_weight = 0 and odometry_rotation_weight = 0; ceres_scan_matcher translation_weight = 5 and rotation_weight = 8. Both localizers were tuned to minimize Time-Trial lap time over multiple maps, with lap time used as a proxy for localization accuracy because no mocap is available at races.
  - SynPF tuned values: α1 = 0.5, α2 = 0.01, α3 = 0.1, α4 = 1.0, lam_thresh = 0.1. That is 5 knobs.
  - Rates: Cartographer pose at 200 Hz vs SynPF at 50 Hz. Hokuyo-class lidar, 10 m range at 40 Hz. IMU and ERPM at 50 Hz.
  - Mocap evaluation (6 Vicon cameras, 4×4 m area, about 1 min of driving): Cartographer RMSE 0.0535 m vs SynPF 0.1998 m. The authors stress that this small track cannot capture slip at the edge of traction.
  - Catastrophic failure case (Figs 6–7): on low grip with wheel spin, Cartographer estimated the car mid-track while it had actually crashed into the boundary, with scan alignment dropping to 15–32%. SynPF, replayed on the same telemetry, stayed at about 97–100% alignment.
  - CPU: SynPF uses 30–50% less CPU than Cartographer. Whole-stack CPU is 268% (Cartographer) vs 169% (SynPF) out of 800% on an i5-10210U. Maximum average latency is 7.5 ms with Cartographer.
  - Velocity RMSE is about 0.25 m/s, from an EKF on ERPM + IMU. The authors suggest optical flow or visual sensors as an improvement.
  - Claimed localization accuracy is below 10 cm. The stack has been tested above 10 m/s and on tracks over 140 m long.
  - The paper's literature survey says localization in F1TENTH is usually pose-graph SLAM (Cartographer, slam_toolbox) or MCL (AMCL, Walsh & Karaman PF, SynPF).
**Evans et al., "Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks," arXiv 2402.18558, 2024 (simulation).** — [arXiv HTML](https://arxiv.org/html/2402.18558v2)
  - The particle filter "remains the most commonly used method due to its simplicity and robustness," and the Walsh et al. PF is widely reused. slam_toolbox is commonly used for map building. The survey found no SLAM method built specifically for F1TENTH racing.
  - PF error vs particles at 2 m/s on the centre line: about 10 cm with 50 particles, about 4 cm with 1000 particles. 1000 particles take about 10 ms, within a 40 ms (25 Hz) planning period.
  - The PF pose degraded high-performance planners. MPCC completed laps at all friction values with true pose but only up to friction 0.6 with PF pose. Completion rates with estimated pose were "much lower" than with true pose, especially at high friction. Conclusion: "Localisation error plays a significant role in lap times and completion rates," and planners should be evaluated with noisy and delayed localization.
**Walsh & Karaman, CDDT, ICRA 2018 (arXiv 1705.01167).** Introduces near-constant-time 2D ray casting. Supports 2500 particles at 40 Hz with 61 rays per particle (the paper reports a Jetson TX1; a secondary summary says a single CPU thread). This is the basis of the MIT racecar PF and RangeLibc. — [arXiv 1705.01167](https://arxiv.org/pdf/1705.01167); [MIT DSpace](https://dspace.mit.edu/handle/1721.1/119700)
- The SynPF README says 2000–3000 particles were tested safely and warns against 4000 because of CPU blow-up. Range methods: GLT (fastest CPU, memory-heavy), PCDDT, and GPU ray marching. — [ForzaETH/particle_filter](https://github.com/ForzaETH/particle_filter)
**Full-scale**
- TUM IAC: camera+lidar localization showed "no benefit over a redundant differential GNSS setup at open-sky race tracks." The final estimator fused two GNSS receivers and their IMUs. GNSS antenna-baseline heading was unreliable, so heading came from velocity. — [Betz et al., arXiv 2205.15979](https://arxiv.org/pdf/2205.15979)
- Stahl, Wischnewski, Betz & Lienkamp (TUM), "ROS-based localization of a race vehicle at high-speed using LIDAR," E3S Web Conf. 95:04002, 2019. Modified ROS AMCL motion and measurement updates for the Roborace DevBot. The lidar pose was fused as parallel redundant information in a Kalman filter. This is the origin of the "TUM motion model" used by SynPF. A survey reports 0.086 m mean absolute lateral error at 150 km/h with LiDAR maps; I could not confirm whether that figure comes from this exact paper. — [E3S](https://www.e3s-conferences.org/10.1051/e3sconf/20199504002); [survey arXiv 2202.07008](https://arxiv.org/pdf/2202.07008)

### Inferences
- The F1TENTH evidence *contradicts* a blanket "graph is more robust" claim. Under good odometry the graph localizer is more accurate. Under slip, which is the dominant real-car stressor at 8 m/s, the static-map PF is more robust. ForzaETH's Cartographer configuration with zero odometry weights in the pose-graph optimization but non-zero ceres prior weights shows how heavily the local scan matcher leans on the odometry-propagated prior.
- SynPF's tuned set (4 alphas + lam_thresh) exceeds the user's "≤3 knobs" preference. The physically meaningful knobs are likely slip-dependent translational and rotational noise, which suggests room for a physically parameterized motion model.

### Gaps
- I found no F1TENTH paper that quantifies localization under *map change* (moved barriers, added obstacles) or under opponent occlusion.
- I found no published count of which localizer competition teams use; the "most common" claims are qualitative (Evans et al.).
- No 2025–2026 F1TENTH/RoboRacer localization-specific evaluation paper surfaced in searches.

## B2. Motion inputs used in racing localizers (odometry, slip, IMU, ERPM scale)

### Takeaway
F1TENTH odometry comes from VESC ERPM (scaled by speed_to_erpm_gain) plus the *commanded* steering angle. It is strongly corrupted by tire slip. ForzaETH pre-filters it with a robot_localization EKF that fuses IMU yaw rate and heading plus full wheel twist, and feeds the filtered odometry to the localizer. IMU linear acceleration is excluded as too noisy. Lateral velocity is effectively assumed to be 0 (no sideslip modeled). Calibration of the ERPM gain is a manual distance-comparison procedure.

### Cited Findings
- ERPM odometry is computed in the VESC and combined with the commanded steering angle using the F1TENTH implementation. It "can be significantly affected by tire-slip." — [ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- ForzaETH's EKF (robot_localization, two_d_mode, omnidirectional point-mass model, 50 Hz) fuses IMU angular velocity and heading plus the full twist from wheel odometry. IMU linear accelerations are not used because of "significant noise due to shaking" and sensitivity to IMU mounting. With no lateral acceleration input, lateral velocity is assumed to be 0 m/s, i.e. no lateral slip. Vehicle-specific models were tried, but the point-mass model "was observed to be more robust to significantly varying track conditions." The fusion configuration was chosen using mocap ground truth. Static covariances: VESC vx 0.02, vy 0.05; VESC x, y, yaw 0.25, 0.5, 0.4. — [ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- The odometry prior matters downstream: "later localization modules are significantly sensitive to the accuracy of the odometry prior" (citing Lim et al.). — [ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- The SynPF README defines motion in the car frame, with the TUM model (rotation/translation noise, lam_thresh minimum translation) and an experimental "arc" (kinematic bicycle) model. Neither the README nor the paper states whether the PF consumes odometry pose deltas or integrates velocity. — [ForzaETH/particle_filter](https://github.com/ForzaETH/particle_filter); [Lim et al.](https://arxiv.org/html/2401.07658v3)
- F1TENTH official calibration: odometry is estimated from motor ERPM and servo angle. Tune speed_to_erpm_gain by comparing a tape-measured distance with the reported odometry distance, adjusting "on the order of thousands." Maximum speed in m/s = max ERPM / gain. — [F1TENTH docs, Calibrating the Odometry](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html)
- The UNIST unicorn-racing team blog (2026-02-03) has posts on ERPM gain calibration and servo parameters. Per a search snippet, it gives a theoretical gain from pole pairs, gear ratio and wheel radius, warns that miscalibration causes drift and localization failure, and calls odometry-based calibration "very noisy." Accessed via a mirror only; not fully read. — [unicorn-racing ERPM post (mirror)](https://gh.hhj520.top/HMCL-UNIST/unicorn-racing/blob/e068f63a4fecd78c8c7ef323e1b8cacef0400f33/_posts/2026-02-03-erpm-gain-calibration/2026-02-03-erpm-gain-calibration-en.md)
- Another F1TENTH car used an EKF over motor encoder + IMU for odometry, then refined it with SLAM scan alignment to a pre-built map. — [arXiv 2409.19356](https://arxiv.org/html/2409.19356v1)

### Inferences
- Because the steering input to odometry is *commanded* rather than measured, yaw-rate error grows with understeer at speed. Substituting the IMU gyro for odometry yaw rate (as ForzaETH does in the EKF) is the main slip mitigation available without extra sensors.
- Sideslip is unmodeled in every F1TENTH localizer found. The TUM model's narrowing of lateral uncertainty at speed is a prior *against* lateral motion, which may be wrong exactly when the car slides. This is a potential gap: a slip-aware or sideslip-aware motion model with physical parameters.

### Gaps
- I found no quantitative study separating ERPM gain error from slip error in F1TENTH localization.
- I found no evaluation of velocity-integration vs displacement-delta odometry input for PFs at 40 Hz lidar rates.

## B3. Failure modes at speed

### Takeaway
The documented failure modes are: (1) odometry degradation from slip, which hits graph/scan-matching localizers hardest (catastrophic in ForzaETH's Cartographer case); (2) corridor or straight degeneracy (the longitudinal direction is unconstrained), which SynPF's boxed beam layout targets; (3) motion distortion within a scan at speed; (4) planner sensitivity to pose error and latency; (5) black or absorptive surfaces. Self-similar tracks causing wrong global localization, and opponent occlusion, are *not* quantified in any racing paper found.

### Cited Findings
- Slip: see B1. Cartographer misplaced the car mid-track while it was actually in the barrier, with scan alignment of 15–32%. — [ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- Corridor degeneracy: the race track is corridor-like, and SynPF's boxed layout spaces beam intersections uniformly along a corridor of configurable aspect ratio. — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3). In general lidar SLAM, long corridors cause degeneracy along the corridor's longitudinal direction; localizability-aware constraints reduced ATE on SubT-MRS Long Corridor (11.92 m vs 19.63 m for the next best). — [LP-ICP, arXiv 2501.02580](https://arxiv.org/pdf/2501.02580). A 2025 PF-SLAM paper detects degeneracy from the spread of the particle distribution. — [arXiv 2502.11486](https://arxiv.org/html/2502.11486v2)
- Motion distortion: at higher speeds, lidar motion distortion matters more and odometry degrades through slip; in a field study, fast rotation caused localization failure. — [Baril et al., arXiv 2111.13981](https://arxiv.org/pdf/2111.13981). De-skewing reduced localization error "by an order of magnitude" in Norlab's extreme-motion registration work. — [Deschênes et al. 2021](https://norlab.ulaval.ca/pdf/Deschenes2021.pdf). Older work corrects 2D lidar distortion for autonomous-racing localization assuming constant velocity and turn rate within a scan. — [Renzler et al.](https://tobiasrenzler.com/documents/lidar_distortion_correction.pdf)
- Localization error and latency hurt planners: MPCC lost lap completion above friction 0.6 when using PF pose. — [Evans et al. 2024](https://arxiv.org/html/2402.18558v2)
- Black tubes / absorptive barriers require a lower max_range and a higher z_max. — [ForzaETH/particle_filter](https://github.com/ForzaETH/particle_filter)
- Self-similarity: in a simulated office, Cartographer pure localization "always found wrong data associations" under heavy map mismatch. — [Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443). The 2026 Sensors benchmark attributes SLAM Toolbox degradation to AMCL jitter in geometrically repetitive corridors. — [Sensors 2026](https://pmc.ncbi.nlm.nih.gov/articles/PMC13364119/)

### Inferences
- Rough arithmetic: at 8 m/s with a 40 Hz scanner the car moves about 0.2 m per scan (8/40). At a 270° Hokuyo sweep of about 25 ms, the first and last beams differ by up to about 0.2 m in translation, plus rotation in corners. That error is comparable to the 5–10 cm accuracy level reported. De-skewing with IMU or odometry should therefore matter at the target speeds, yet no F1TENTH localizer paper reports it.
- Opponent cars produce short readings, which beam-model z_short or a distance filter should absorb. But at close following distance (1 m trailing in ForzaETH) they can occlude a large angular sector. No quantification was found.

### Gaps
- I found no racing paper on wrong-mode global localization on self-similar tracks, or on recovery (kidnapping) at speed.
- I found no measurement of deskew benefit for 2D lidar on F1TENTH.
- I found no study on opponent occlusion fraction vs localization error.

## B4. Evaluation methodology with real data

### Takeaway
Options are: (1) mocap (ForzaETH: 6 Vicon cameras, 4×4 m only, too small to excite slip); (2) RTK-GPS outdoors (Dominguez: 1–3 cm σ); (3) relation-based metrics without global ground truth (Kümmerle 2009); (4) ATE/RPE tools (evo, rpg_trajectory_evaluation, as used by Vega-Torres); (5) proxy metrics without ground truth: scan alignment % (fraction of scan points on map boundaries), lateral error to the race line, lap time and its σ, and success thresholds (Sun: <1 m / <25°). For racing, ForzaETH openly uses lap time as the proxy because mocap does not scale to race-size tracks (30–150 m).

### Cited Findings
- Kümmerle, Steder, Dornhege, Ruhnke, Grisetti, Stachniss, Kleiner, "On measuring the accuracy of SLAM algorithms," Autonomous Robots 27(4):387–407, 2009. The metric uses only relative relations between poses, avoiding global-frame shortcomings. Relations were obtained by manually matching laser observations, and the metric lets different SLAM approaches and sensors be compared. — [Freiburg PDF](https://gki.informatik.uni-freiburg.de/papers/kuemmerle_et_al_auro09.pdf)
- Scan alignment and lateral error were used as racing metrics, with mocap validation limited to 4×4 m. Lap time is the proxy at races. — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3); [ForzaETH Race Stack](https://arxiv.org/pdf/2403.11784)
- RTK-GPS ground truth with 1–3 cm σ, over 23 days and 12.42 km. — [Dominguez et al. 2020](https://arxiv.org/pdf/2003.07726)
- Vega-Torres used the evo (Grupp 2017) and Zhang & Scaramuzza 2018 tools for RMSE. Convergence was defined as within 0.5 m, with failure if not converged within 95% of the sequence. — [Vega-Torres et al. 2023](https://arxiv.org/pdf/2308.05443)
- Sun et al. used a SLAM-built map from session 1 as the localization map and SLAM on session 2 as ground truth, which is acceptable because few changes occur within a single recording. — [Sun et al. 2016](https://gki.informatik.uni-freiburg.de/papers/sun-etal-iros2016.pdf)

### Inferences
- For a 1:10 car on a large track without mocap, a practical protocol is: offline SLAM with loop closure on the same bag as reference (Sun's method), plus Kümmerle relations or RPE, plus scan alignment / map-consistency, plus lap-time σ. Then repeat across sessions where the map changed and across tire-grip conditions (the tape trick, 26 N vs 19 N) to cross the two stressors.

### Gaps
- I found no standard public small-scale racing localization benchmark with ground truth over full-size tracks. The ForzaETH mocap data covers 4×4 m only.
