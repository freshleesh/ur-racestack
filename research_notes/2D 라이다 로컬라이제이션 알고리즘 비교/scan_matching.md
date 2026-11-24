# Scan-to-Map Registration (Scan-Matching) 2D Lidar Localization — Per-Method Notes

Scope: non-particle, non-graph localizers that register each 2D scan against a prior map. Context: F1TENTH-class car, Hokuyo-type 2D lidar at ~40 Hz, VESC wheel odometry, IMU, up to ~8 m/s, self-similar tracks, maps that change between sessions. Research date: 2026-11-11.

Source-quality legend: **[P]** primary source fetched and read this session. **[S]** search-result snippet or secondary source (not read in full). **[K]** standard background knowledge with a canonical URL that was *not re-fetched* this session; treat it as needing verification. Budget limits (about 20 tool calls) meant several primary PDFs could not be read in full. Those cases are listed under Gaps.

Methods covered: (1) Correlative Scan Matching, CSM (Olson 2009). (2) Hector-style Gauss-Newton scan-to-map. (3) NDT / NDT-MCL. (4) ICP / PL-ICP (Censi) / libpointmatcher. (5) KISS-ICP / Kinematic-ICP and their localization forks. (6) EKF/UKF fusion of scan-match poses (robot_localization). (7) iris_lama / LaMa. (8) F1TENTH-specific scan-matching localizers.

---

## Q1. Estimator type, and how the motion prior / initial guess is formed

### Takeaway
Every method here is a **single-hypothesis local optimizer** (or, for CSM, a bounded exhaustive search) seeded by a prediction. KISS-ICP uses a constant-velocity prediction. Kinematic-ICP and its F1TENTH fork use wheel-odometry increments. Hector uses the previous pose, optionally with odometry. CSM searches a window around the prior. EKF/UKF wrappers turn these into a filtered state. NDT-MCL is the exception: it is a particle filter that uses the NDT representation.

### Cited Findings
- **CSM (Olson, ICRA 2009, DOI 10.1109/ROBOT.2009.5152375).** "Real-time correlative scan matching" is presented as novel implementations that make exhaustive correlative matching real-time. It has a multi-resolution variant for CPUs and a parallel variant for GPUs. — [OpenAlex record](https://api.openalex.org/works/doi:10.1109%2FROBOT.2009.5152375) [S]
- CSM multi-resolution detail: a high-resolution lookup table (3 cm) and a low-resolution one (30 cm). Each low-res cell stores the **max** of its high-res children, so the low-res score is an upper bound. That lets branches be pruned without ever discarding the true peak. The prior defines a search window (x, y, θ). — [CSDN summary of Olson 2009](https://blog.youkuaiyun.com/weixin_30348519/article/details/97521474) [S, secondary; verify against original]
- Olson's follow-up M3RSM (ICRA 2015) states that its method "makes exhaustive (and thus local-minimum-proof) matching practical, even for large positional uncertainties." — [Olson 2015 PDF](https://april.eecs.umich.edu/pdfs/olson2015scanmatch.pdf) [S]
- **Hector (Kohlbrecher et al., SSRR 2011, "A Flexible and Scalable SLAM System with Full 3D Motion Estimation").** It formulates least squares over laser endpoints matched against the occupancy grid and solves it with **Gauss-Newton**. It uses bilinear interpolation of occupancy values and gradients for sub-cell accuracy. It matches against a **multi-resolution map pyramid**, coarse to fine, with each level's result seeding the next. — [hector_slam ROS wiki](https://wiki.ros.org/hector_slam); [TU Darmstadt author PDF (link returned 404 this session)](https://web.sim.informatik.tu-darmstadt.de/publ/download/2011_SSRR_KohlbrecherMeyerStrykKlingauf_Flexible_SLAM_System.pdf); descriptions via [Occupancy-SLAM arXiv 2502.06292](https://arxiv.org/html/2502.06292v3) [S]
- The hector_mapping wiki says it "can be used without odometry as well as on platforms that exhibit roll/pitch motion." — [hector_mapping wiki](https://wiki.ros.org/hector_mapping) [S]
- **KISS-ICP (Vizzo et al., RA-L 2023, arXiv 2209.15397)** [P]. It is sequential point-to-point ICP. It uses a **constant-velocity model** for two things: (a) the initial guess T_pred, and (b) deskewing. The source points are S = T_{t-1}·T_pred·p. The paper notes that 10–20 Hz scans make constant velocity a good approximation. It uses no IMU. — [KISS-ICP paper PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf); [arXiv abstract](https://arxiv.org/abs/2209.15397)
- **Kinematic-ICP (Guadagnino, Mersch et al., ICRA 2025, arXiv 2410.10277).** It is lidar odometry for planar wheeled robots. It adds **kinematic constraints inside the point-to-point ICP optimization**, so the estimated motion follows platform kinematics. It also **dynamically adjusts the relative influence of wheel odometry and lidar**, which the abstract says helps in "feature-poor settings like corridors." The authors say it is deployed in Dexory's warehouse fleet. — [arXiv 2410.10277](https://arxiv.org/abs/2410.10277) [S/P abstract]
- **PARKasd/kinematic_localization** (ROS 2 Jazzy, targets F1TENTH/RoboRacer) [P]. It waits for wheel odometry that brackets the scan end. It uses that **relative odometry motion as the registration prior and for deskewing**. It optionally compensates chassis tilt. It then registers against a **frozen voxel map**, gates the result, and optionally smooths it. It adds a soft optional lateral DOF to the Kinematic-ICP (non-holonomic) core, which is relevant for drifting/sliding race cars. It needs an approximate initial pose (RViz /initialpose). — [GitHub README](https://github.com/PARKasd/kinematic_localization)
- **iris_lama / LaMa** [P]. "Localization based on scan matching": a fast scan-matching approach supported by a continuous likelihood field. The ROS wrapper exposes the optimizer choice: Gauss-Newton ("gn", default) or Levenberg-Marquardt ("lm"). — [iris_lama](https://github.com/iris-ua/iris_lama); [iris_lama_ros](https://github.com/iris-ua/iris_lama_ros) [S for optimizer flag]
- Related LaMa papers by Pedrosa, Pereira and Lau. "A Non-Linear Least Squares Approach to SLAM using a Dynamic Likelihood Field," J. Intelligent & Robotic Systems vol. 93, 2019. "A Sparse-Dense Approach for Efficient Grid Mapping," ICARSC 2018. Earlier: "Online SLAM Based on a Fast Scan-Matching Algorithm," LNCS 2013. — [iris_lama README / search results](https://github.com/iris-ua/iris_lama); [Springer LNCS 2013](https://springerlink.bibliotecabuap.elogim.com/content/pdf/10.1007/978-3-642-40669-0_26.pdf) [S]
- **NDT-MCL (Saarinen, Andreasson, Stoyanov, Lilienthal, IROS 2013).** It is MCL in which **both map and sensor data use the Normal Distributions Transform**. It is a particle filter, not a single-hypothesis method, and is included only because it is the main NDT localizer. — [IRI UPC listing](https://www.iri.upc.edu/publications/show/1499); [isc.ac record](https://manuscript.isc.ac/inventory/49/663383.htm) [S]
- **icp_localization_ros2** (port of ETH's ROS 1 icp_localization). It localizes a lidar in a given map with **libpointmatcher ICP**. — [GitHub baiyeweiguang/icp_localization_ros2](https://github.com/baiyeweiguang/icp_localization_ros2) [S]

### Inferences
- With a 40 Hz scan and 8 m/s, the inter-scan displacement is about 0.2 m. That is well inside the convergence basin of any of these local optimizers, *provided* the prior is roughly correct. The dangerous term is yaw rate during a slide, where wheel odometry is wrong. A constant-velocity prior (KISS-style) or an IMU-gyro yaw prior is more robust than VESC odometry there. Kinematic-ICP's non-holonomic constraint is a liability in slides, which is presumably why the F1TENTH fork adds a "soft lateral DOF."
- For the user's "≤3 knobs" philosophy, KISS-ICP's design is the most aligned. Its threshold and kernel scale are self-tuning from motion-prediction error (see Q3).

### Gaps
- I could not read Olson 2009 in full. The exact search-window sizing and the decision of whether to use 2- or 3-level resolution are unverified.
- I could not open the Hector 2011 PDF (404). The exact pyramid depth is unverified; my recollection is 3 levels, but this is not confirmed this session.
- I did not obtain the LaMa localization paper's own text, so the exact residual definition and whether odometry enters as a prior or only as the initial guess are unverified.

---

## Q2. Observation model / cost and map representation

### Takeaway
There are four families: (a) **correlation score on a rasterized likelihood grid** (CSM). (b) **Occupancy/likelihood interpolated value with Gauss-Newton** (Hector, LaMa with a distance field). (c) **Gaussian-cell (NDT) likelihood**. (d) **Point-to-point / point-to-line ICP** against point maps (KISS-ICP voxel hash, PL-ICP, libpointmatcher).

### Cited Findings
- CSM: the score is a sum of lookup-table values at the projected scan endpoints, using a rasterized (blurred) likelihood grid. Two resolutions are used, with max-pooling into the coarse grid. — [CSDN summary](https://blog.youkuaiyun.com/weixin_30348519/article/details/97521474) [S]
- Hector: the residual is 1 − M(S_i(ξ)), where M is the bilinearly interpolated occupancy value at each transformed endpoint. It is minimized with Gauss-Newton on a pyramid of occupancy grids. — [Occupancy-SLAM review](https://arxiv.org/html/2502.06292v3) [S]
- LaMa: a **continuous likelihood field** built from a **DynamicDistanceMap**. That map gives the distance to the nearest occupied cell and implements the dynamic Euclidean distance map of **Lau, Sprunk & Burgard (2013)**, which supports incremental updates. — [iris_lama README](https://github.com/iris-ua/iris_lama) [P]
- NDT: the map is a grid of cells, each holding a Gaussian (mean, covariance) of points. NDT-MCL uses NDT for both map and scan, and requires an NDT Occupancy Map (NDT-OM). — [IRI UPC listing](https://www.iri.upc.edu/publications/show/1499) [S]
- KISS-ICP map [P]: a **voxel grid stored in a hash table**. Voxel size v = 0.01·r_max, with up to N_max = 20 points per voxel. Scans are downsampled twice: α=0.5·v for the map merge and β=1.5·v for registration, keeping one point per voxel. Voxels outside max range are removed, so it is a *local* sliding map. Correspondences come from nearest neighbours in the voxel grid. The cost is the Geman-McClure-weighted sum of point-to-point residuals. The authors explicitly avoid normals because normals are unreliable with sparse or noisy lidars. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- kinematic_localization map: a `.kissmap` point map. A `pgm_to_kissmap.py` script converts ROS occupancy YAML+PGM/PNG and assumes zero origin yaw. Localization uses max_range 12 m; mapping uses 30 m. — [GitHub README](https://github.com/PARKasd/kinematic_localization) [P]
- PL-ICP (Censi, ICRA 2008, "An ICP variant using a point-to-line metric") uses point-to-line distance to the segment between the two nearest reference points. The F1TENTH course teaches PL-ICP as the improvement over vanilla ICP, noting vanilla ICP "may be slow to converge, and the choice of the initial guess is paramount." — [F1TENTH coursekit Lecture 9](https://f1tenth-coursekit.readthedocs.io/en/stable/lectures/ModuleC/lecture09.html) [S]; [scan matching blog](https://smejkka3.github.io/2020/11/14/scan_matching.html) [S]

### Inferences
- Distance-field methods (LaMa, Hector) give smooth gradients and need no nearest-neighbour search. They are the cheapest per iteration on an embedded CPU, and they work directly with the ROS occupancy grid the user already has.
- Point-to-point ICP against a PGM-converted point map (KISS/Kinematic) is simple. However, its correspondence quality depends on the map-to-point conversion spacing (`--downsample`).

### Gaps
- Exact PL-ICP convergence claims could not be verified because the Censi research page returned a TLS certificate error. My recollection is "quadratic convergence in a finite number of steps vs linear for vanilla ICP"; this is unverified this session.
- I did not verify Biber & Straßer 2003 (IROS, "The Normal Distributions Transform: a new approach to laser scan matching") numbers in this session.

---

## Q3. Robustness: map ≠ reality, dynamic objects, outlier rejection

### Takeaway
Only KISS-ICP has a principled, *self-tuning* outlier scheme: an adaptive correspondence gate (τ = 3σ) plus a Geman-McClure kernel whose scale follows σ. LaMa's dynamic distance map supports incremental map updates. NDT-MCL accuracy degrades with semi-static objects. Most classic implementations rely on fixed max-correspondence distances or simply on dense static structure.

### Cited Findings
- KISS-ICP adaptive threshold [P]. The method computes a Gaussian over the maximum point displacement δ(ΔT) caused by deviation of the *corrected* pose from the constant-velocity prediction. It uses only steps where δ > δ_min = 0.1 m, so σ does not collapse when the robot is static or cruising. It sets **τ_t = 3σ_t**. The Geman-McClure kernel ρ(e) = (e²/2)/(κ_t + e²) uses scale κ_t = σ_t/3, adapted online. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- KISS-ICP default parameters [P]: τ0 = 2 m; δ_min = 0.1 m; N_max = 20; v = 0.01·r_max; α = 0.5; β = 1.5; ICP convergence γ = 1e-4. They are claimed to need no retuning across automotive, UAV, segway-like and handheld platforms. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- KISS-ICP sensitivity to a *fixed* threshold (KITTI rel. translation error %) [P]. Seq 00: 0.54 / 0.51 / 0.53 at τ = 0.3 / 0.5 / 1.0 m. Seq 04: 0.39 / 0.41 / 0.37 at τ = 0.3 / 0.5 / 1.0 m. This is a partial table read; the 2 m and adaptive columns were not fully extracted. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- A later NDT paper by Saarinen's group says NDT-MCL's accuracy "decreased in dynamic environments with semi-static objects." That motivated the dual-timescale DT-NDT-MCL (ICRA 2014), which outperformed NDT-MCL in all three test cases. — [search results incl. Schmiedel IROS 2015 / iri.upc](https://www.iri.upc.edu/publications/show/1499) [S]
- LaMa's DynamicDistanceMap implements incremental (dynamic) Euclidean distance updates (Lau, Sprunk, Burgard 2013). This is the same machinery LaMa uses for online SLAM, so the map can be updated rather than rebuilt. — [iris_lama README](https://github.com/iris-ua/iris_lama) [P]
- kinematic_localization performs a result "check" (gating) and optional smoothing after registration. It publishes `~/diagnostics`. — [GitHub README](https://github.com/PARKasd/kinematic_localization) [P]
- Racing evidence on odometry degradation (Lim et al., ForzaETH, DATE 2024, arXiv 2401.07658) [P]. With grippy tires, Cartographer, a pose-graph method whose front end is scan-matching, had a lateral error of 6.86 cm against SynPF's 8.22 cm. With taped, slippery tires (low-quality odometry), Cartographer worsened by about 67%, to 11.43 cm, and its scan-alignment score dropped 11.0%. SynPF went to 7.68 cm (−6.9%). This shows that scan-matching front ends that lean on odometry suffer when wheels slip. — [arXiv 2401.07658](https://arxiv.org/pdf/2401.07658)

### Inferences
- Sessions where the map changes (cones and barriers moved, people) favour (a) robust kernels with adaptive scale (KISS-style), and (b) distance-field maps that can be refreshed (LaMa). A fixed Hector or PL-ICP gate will either reject true structure or accept moved objects.
- The ForzaETH result is the strongest racing-specific evidence. A pure scan matcher that trusts wheel odometry as its prior should be expected to degrade with tyre slip. Use a gyro-yaw or constant-velocity prior, or inflate the prior covariance when slip is detected.

### Gaps
- I found no published quantitative evaluation of LaMa or Hector localization under map change.
- I could not verify libpointmatcher's outlier filters (e.g., TrimmedDistOutlierFilter, SurfaceNormal/Max-distance filters) this session. My recollection is that it uses configurable YAML filter chains; this is unverified.

---

## Q4. Computational cost / rate on embedded CPU

### Takeaway
All of these methods are cheap for 2D scans with roughly 1080 beams. KISS-ICP runs well above sensor rate even on 3D clouds. LaMa claims a Raspberry Pi 3B+ is enough. None of the scan-matching approaches needs a GPU, except optionally CSM's parallel variant.

### Cited Findings
- KISS-ICP on KITTI-raw (3D, 64-beam) [P]: average **38 Hz** with deskewing (constant velocity or IMU) and **51 Hz** without. For comparison: CT-ICP 15 Hz, MULLS 12 Hz, IMLS-SLAM 1 Hz. The paper claims it runs "faster than the sensor frame rate in all presented datasets." — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- KISS-ICP: computing per-range adaptive thresholds instead of r_max gave "no difference in results but a 3-fold increase of the overall runtime." — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf) [P]
- LaMa: the README claims low computation and memory, names the Raspberry Pi 3 Model B+ as the minimum viable computer, and says online SLAM runs in real time on a TurtleBot with an RPi 3B+. It gives no localization Hz benchmark. — [iris_lama](https://github.com/iris-ua/iris_lama) [P]
- CSM: the multi-resolution design targets real-time on conventional CPUs, and there is a GPU-parallel variant. — [OpenAlex record](https://api.openalex.org/works/doi:10.1109%2FROBOT.2009.5152375) [S]
- For contrast, in MCL "a large proportion of computation effort … is in evaluating the expected sensor range," which needs rangelibc acceleration (cddt / glt / LUT). Scan matchers avoid ray casting entirely. — [arXiv 2401.07658](https://arxiv.org/pdf/2401.07658) [P]; [CL2-UWaterloo particle_filter](https://github.com/CL2-UWaterloo/particle_filter) [S]

### Inferences
- A 2D 1080-beam scan is about 100× fewer points than a KITTI frame. Running KISS-style point-to-point ICP at 40 Hz on a Jetson or Raspberry Pi-class ARM core is very likely to be feasible, and a Rust port is plausible. A distance-field Gauss-Newton matcher (LaMa/Hector style) costs roughly O(N_beams × iterations) bilinear lookups. That is sub-millisecond scale, which is an inference and has not been measured.

### Gaps
- I found no published 2D-specific timing for KISS-ICP, Kinematic-ICP, LaMa localization or PL-ICP on ARM.

---

## Q5. Reported accuracy, datasets, vehicles, speeds

### Takeaway
The quantitative numbers are mostly odometry metrics on automotive 3D datasets (KISS-ICP) or industrial and indoor results (NDT-MCL). The only racing-speed numbers in this scope are the ForzaETH Cartographer-versus-SynPF figures (6.86–11.43 cm lateral error).

### Cited Findings
- KISS-ICP KITTI-raw (rel. translation error %) [P]: 0.49 with constant-velocity deskew, 0.51 with IMU deskew, 0.91 without deskewing. For comparison: CT-ICP 0.55, IMLS-SLAM 0.71, MULLS 1.41. The paper reports it beats all public systems on KITTI odometry except CT-ICP, and "outperforms all state-of-the-art approaches by a large margin" on MulRan. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf)
- NDT-MCL: the paper reports substantially improved accuracy and repeatability over grid-map MCL on lab and industrial datasets. A third-party review cites best mean accuracy of 2.4 cm (dynamic test) and below 2 cm (static and slip tests). — [IRI UPC](https://www.iri.upc.edu/publications/show/1499) [S, secondary numbers]
- ForzaETH (F1TENTH car, same track, 10 laps per condition) [P]. Cartographer lateral error was 6.86 cm with high-quality odometry and 11.43 cm with low-quality odometry. SynPF was 8.22 cm and 7.68 cm. In the slippery case, SynPF's lap time was about 0.15 s faster. — [arXiv 2401.07658](https://arxiv.org/pdf/2401.07658)
- Kinematic-ICP: evaluated in large-scale warehouses and outdoors, claiming better accuracy than wheel odometry and common lidar odometry. No numbers were in the abstract. — [arXiv 2410.10277](https://arxiv.org/abs/2410.10277) [S]

### Gaps
- Hector, LaMa and PL-ICP localization accuracy numbers were not retrieved.
- I found no scan-to-map (non-PF) localizer benchmark at F1TENTH speeds (5–8 m/s).

---

## Q6. Covariance / uncertainty output

### Takeaway
Options are Censi's closed-form ICP covariance (2007, known to be optimistic), the CSM covariance from the correlation surface, the Gauss-Newton inverse Hessian (Hector/LaMa style), and none at all (KISS-ICP). None is well calibrated without inflation.

### Cited Findings
- Censi, "An accurate closed-form estimate of ICP's covariance," ICRA 2007. It addresses the fact that prior estimates were "either inaccurate or … too expensive" for online use. — [record](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_ieee_primary_4209579) [S]
- Censi's formula is considered "largely optimistic" in 3D (CELLO-3D, Landry et al., arXiv 1810.01470). Another paper says it is accurate for point-to-plane ICP in a *noiseless* context. — [CELLO-3D](https://arxiv.org/pdf/1810.01470); [arXiv 1909.05722](https://arxiv.org/pdf/1909.05722.pdf) [S]
- The csm library includes `icp_covariance.m` and a `sm_cov_bengtsson_improved` field, i.e., it supports both a Bengtsson-style and a Censi covariance. — [IRI GitLab csm commit](https://gitlab.iri.upc.edu/labrobotica/algorithms/csm/-/commit/00ebdd3e7a67abbb690128e99b24cd67d0c984be) [S]
- Olson 2009 discusses computing the covariance from the correlation response over the search window. That makes it multi-modal-aware and more honest in ambiguous geometry than a Hessian. — [CSDN summary](https://blog.youkuaiyun.com/weixin_30348519/article/details/97521474) [S, details unverified]
- kinematic_localization does not document pose covariance. — [GitHub README](https://github.com/PARKasd/kinematic_localization) [P]
- The KISS-ICP paper presents no covariance output. Only σ_t, the motion-prediction deviation, is computed, and it is used for gating. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf) [P]

### Inferences
- For EKF fusion on a self-similar track, the CSM correlation-surface covariance, or a Hessian with degeneracy-aware inflation, is preferable to Censi's closed form, which is optimistic. The KISS-style σ_t can serve as a cheap, data-driven covariance proxy.

### Gaps
- I did not verify whether LaMa or Hector publish a covariance in ROS messages.

---

## Q7. Degeneracy detection (corridors, long straights)

### Takeaway
Zhang, Kaess & Singh (ICRA 2016) give the standard tool: eigen-analysis of the Hessian with a degeneracy factor, plus "solution remapping," which updates only well-conditioned directions. Kinematic-ICP handles corridors implicitly by re-weighting wheel odometry. Exhaustive CSM / M3RSM avoids local minima but not intrinsic ambiguity.

### Cited Findings
- Zhang, Kaess, Singh, "On Degeneracy of Optimization-based State Estimation Problems," ICRA 2016, pp. 809–816. The method determines and separates degenerate directions and partially solves only in well-conditioned ones. It contributes a closed-form degeneracy factor and "solution remapping," tested on a 6-DOF camera+lidar ego-motion problem. — [CMU RI page](https://www.ri.cmu.edu/publications/on-degeneracy-of-optimization-based-state-estimation-problems); [PDF](https://frc.ri.cmu.edu/~zhangji/publications/ICRA_2016.pdf) [S]
- Kinematic-ICP: dynamic weighting of wheel odometry versus lidar "helps in feature-poor settings like corridors." — [arXiv 2410.10277](https://arxiv.org/abs/2410.10277) [S]
- TUM's PF work proposes a "boxed" lidar beam layout. Race tracks are corridor-like, and spacing scanlines that way points more beams down the corridor, which improves longitudinal observability. This comes from a PF paper but is directly applicable to scan matching as point selection. — [arXiv 2401.07658](https://arxiv.org/pdf/2401.07658) [P]

### Inferences
- Long straights on a race track are the textbook degenerate case: the longitudinal direction is unobservable with parallel walls. A scan matcher used for localization should compute the smallest eigenvalue of JᵀJ. It should then either (a) remap the update to the well-conditioned subspace and let odometry or IMU carry the degenerate direction, or (b) inflate the covariance in that direction for the EKF. This is one knob (an eigenvalue threshold).

### Gaps
- I found no evidence that iris_lama, hector, csm or KISS-ICP implement explicit degeneracy detection. Upstream code was not checked.

---

## Q8. High-speed behaviour and motion distortion (deskewing)

### Takeaway
KISS-ICP showed that **constant-velocity deskewing alone nearly halves error** (0.91 % → 0.49 % on KITTI-raw) and matches IMU deskewing. The F1TENTH Kinematic-ICP fork deskews with wheel-odometry motion bracketing the scan. Classic 2D packages (Hector, csm, LaMa) assume an instantaneous scan.

### Cited Findings
- KISS-ICP motion compensation uses only the constant-velocity model. KITTI-raw results: no deskew 0.91 %, IMU deskew 0.51 %, constant-velocity deskew 0.49 %. The paper says this simple scheme often beats more complex compensation such as CT-ICP. — [KISS-ICP PDF](https://www.ipb.uni-bonn.de/pdfs/vizzo2023ral.pdf) [P]
- kinematic_localization uses odometry bracketing the scan end for deskewing and stamps outputs at scan-end time. — [GitHub README](https://github.com/PARKasd/kinematic_localization) [P]
- The ForzaETH SynPF paper notes that in racing, grip varies and driving is aggressive. A pure diff-drive or odometry motion model is a poor fit, and odometry quality degradation is a dominant error factor. — [arXiv 2401.07658](https://arxiv.org/pdf/2401.07658) [P]

### Inferences
- At 8 m/s and 40 Hz (25 ms sweep), intra-scan translation is about 0.2 m. At a 3 rad/s yaw rate, intra-scan rotation is about 4.3°, which at 5 m range is about 0.37 m of endpoint skew. Deskewing is therefore **not optional** at race speeds. A gyro-based rotational deskew plus constant-velocity translation is the cheapest robust option.

### Gaps
- I found no measured deskew ablation for 2D lidar at F1TENTH speeds.

---

## Q9. Global localization / kidnapping

### Takeaway
None of the scan-to-map optimizers provides global localization. All need an approximate initial pose. CSM/M3RSM with a large search window is the closest to a bounded relocalizer.

### Cited Findings
- kinematic_localization: "local scan matching only," with no global localization or kidnapped-robot recovery. — [GitHub README](https://github.com/PARKasd/kinematic_localization) [P]
- KISS-ICP lacks loop closure, global optimization and map anchoring, and is not a production localization solution. — [kvynlim write-up](https://kvynlim.github.io/industry-research/30-autonomy-stack/localization-mapping/slam-methods/kiss-icp) [S, secondary]
- M3RSM makes exhaustive matching practical "even for large positional uncertainties." — [Olson 2015](https://april.eecs.umich.edu/pdfs/olson2015scanmatch.pdf) [S]
- Related: CBGL, a fast Monte-Carlo passive global localization method for 2D lidar (arXiv 2307.14247), can serve as an initializer for a scan matcher. — [CBGL arXiv](https://arxiv.org/pdf/2307.14247) [S]

### Inferences
- On self-similar tracks, any coarse relocalizer will be ambiguous. Pair a scan matcher with a start-grid or start-line pose prior, plus a health monitor (match score, inlier ratio, degeneracy) that triggers PF- or CSM-based recovery.

---

## Q10. EKF/UKF fusion of scan-match poses with odometry/IMU (robot_localization)

### Takeaway
The standard ROS pattern is robot_localization: an `ekf_local` (odom + IMU) node, and an `ekf_global` node that adds the scan-matcher pose as an absolute `poseN` input. Its quality hinges on the scan-matcher covariance (Q6), which most matchers do not supply honestly.

### Cited Findings
- I did not fetch the robot_localization documentation this session (see Gaps). Hector's own design includes an EKF for 3D attitude and navigation-filter coupling, per the paper title "Full 3D Motion Estimation." — [hector_slam wiki](https://wiki.ros.org/hector_slam) [S]

### Inferences
- With a Rust core, a small error-state EKF (state: x, y, yaw, v, yaw-rate, gyro bias) is a better fit than robot_localization's generic 15-state model. Inputs would be gyro yaw-rate and VESC speed, with the scan-match pose as the update and degeneracy-inflated covariance. Scan matching's prior then comes from the EKF prediction, which closes the loop.

### Gaps
- robot_localization docs (github.com/cra-ros-pkg/robot_localization, docs.ros.org) were not fetched. Its parameters (two_d_mode, differential, Mahalanobis rejection thresholds) and license (BSD-3, from memory) are **[K] unverified this session**.
- I found no published F1TENTH evaluation of EKF + scan-matcher fusion.

---

## Q11. Open-source availability, license, maturity (as of Nov 2026)

### Cited Findings
- **iris_lama**: C++, BSD-3-Clause, 82 commits. It has a ROS wrapper in the separate iris_lama_ros repository (indexed on index.ros.org). The README does not state ROS 2 support. — [iris_lama](https://github.com/iris-ua/iris_lama) [P]; [index.ros.org iris_lama_ros](https://index.ros.org/r/iris_lama_ros/) [S]
- **KISS-ICP**: github.com/PRBonn/kiss-icp, MIT, C++ core with Python bindings (pip `kiss-icp`). It supports ROS 2; v0.3.0 is the last release with ROS 1 support. — [search summary](https://awesome.ecosyste.ms/projects/github.com%2FPRBonn%2Fkiss-icp) [S]
- **kinematic_localization** (PARKasd): MIT, ROS 2 Jazzy / Ubuntu 24.04. It has 0 stars, 4 commits and no releases, so maturity is very early. Tests cover only config, sync and tilt; there are no replay or robot tests. — [GitHub](https://github.com/PARKasd/kinematic_localization) [P]
- **Kinematic-ICP**: ICRA 2025. No repo URL appeared on the arXiv page. The fork uses it as a submodule. — [arXiv](https://arxiv.org/abs/2410.10277) [S]
- **csm (Censi)**: a mirror is hosted on IRI UPC GitLab. — [IRI GitLab](https://gitlab.iri.upc.edu/labrobotica/algorithms/csm/-/commit/00ebdd3e7a67abbb690128e99b24cd67d0c984be) [S]
- **hector_slam**: a ROS 1 package (hector_mapping). — [ROS wiki](https://wiki.ros.org/hector_mapping) [S]
- **icp_localization_ros2**: a ROS 2 port using libpointmatcher. — [GitHub](https://github.com/baiyeweiguang/icp_localization_ros2) [S]
- **F1TENTH ecosystem**: the dominant localizer is MCL with rangelibc (MIT-RACECAR particle_filter derivatives, ForzaETH SynPF). One UWaterloo F1TENTH workspace lists scan matching as "to be completed." — [CL2-UWaterloo f1tenth_ws](https://github.com/CL2-UWaterloo/f1tenth_ws); [particle_filter](https://github.com/CL2-UWaterloo/particle_filter) [S]

### Gaps
- Unverified this session, from memory: Censi csm GitHub (github.com/AndreaCensi/csm, LGPL-3); laser_scan_matcher in scan_tools (ROS 1, BSD); libpointmatcher (github.com/norlab-ulaval/libpointmatcher, BSD-3); hector_slam repo (github.com/tu-darmstadt-ros-pkg/hector_slam, BSD-3) and its ROS 2 port status; ROS 2 status of iris_lama_ros (I believe there is a `humble` branch but did not confirm); and whether a ROS 2 NDT 2D localizer (e.g., lidar_localization_ros2, which is 3D NDT) fits.
- I found no dedicated "kiss_icp_localization" 2D package beyond PARKasd/kinematic_localization.
