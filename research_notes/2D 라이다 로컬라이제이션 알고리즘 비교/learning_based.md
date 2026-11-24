# Learning-based / learning-augmented 2D lidar localization (status as of Nov 2026)

Scope: methods where a learned component replaces or augments part of 2D-lidar localization. Covered with primary sources: Local_INN (UPenn, F1TENTH) and its follow-ups; neural implicit-map observation models inside MCL (IR-MCL, LocNDF, ENM-MCL, Univ. Bonn); differentiable particle filters (Jonschkowski 2018, Karkus PF-net 2018, Chen & Li survey 2023); learned 2D scan matching, loop closure and odometry (Li et al. 2017, Valente et al. 2019); pose regression from lidar (MoLi-PoseNet). The research budget was limited, so learned 2D place recognition and other F1TENTH groups are only partly covered (see Gaps).

Context for the reader: a 1:10 car with a Hokuyo-class 2D lidar at about 40 Hz, VESC odometry and an IMU, speeds up to about 8 m/s, self-similar tracks, and maps that change between sessions.

---

## Q1. What is learned vs. classical, and what is the estimator at run time?

### Takeaway
Only Local_INN is close to a "pure network" localizer, and even it relies on the previous pose (as a "zone" condition) plus an optional EKF with wheel odometry. The best-performing 2D methods (IR-MCL, LocNDF, ENM-MCL) keep a classical MCL particle filter and odometry motion model and learn only the map / observation model. Differentiable PFs learn both the motion and measurement models end-to-end, but none has been shown with 2D lidar.

### Cited Findings
**Local_INN (Zang, Zheng, Betz, Mangharam, UPenn; arXiv 2209.11925, Sep 2022; arXiv only, no venue listed)**
- Runs a normalizing-flow invertible neural network (INN). The forward path maps pose to scan, which acts as an implicit map. The reverse path maps scan plus a sampled latent z to pose, which is localization. "Map files are no longer needed when localizing." — [arXiv abs](https://arxiv.org/abs/2209.11925), [PDF](https://arxiv.org/pdf/2209.11925)
- Architecture: pose x∈R³, latent z∈R⁶. The pose is lifted by positional encoding to R^{6L}. The scan goes through a VAE encoder: 270 ranges become a 54-dim code (1-layer MLP encoder, 2-layer MLP decoder). The INN has 6 coupling layers. — [PDF](https://arxiv.org/pdf/2209.11925)
- Map symmetry is handled with a conditional input. The previous pose is rounded into one of N³ zones (N=10, σ² about 0.5 m of noise added in training) and fed to every coupling block, so the run-time estimator needs a prior pose. Sampling z gives a batch of poses whose covariance is used. — [PDF](https://arxiv.org/pdf/2209.11925)
- Run-time variants reported: INN alone; INN plus an EKF (kinematic bicycle motion model with vehicle odometry, INN pose and covariance as the observation); INN plus EKF on TensorRT. — [PDF](https://arxiv.org/pdf/2209.11925)

**Same-group follow-ups**
- PoseINN (Zang, Amine, Mangharam; arXiv 2404.13288, Apr/May 2024) applies the same INN pose-regression idea to camera images. It trains on offline-rendered low-resolution synthetic data "for a given scene" and is deployed on a mobile robot. — [arXiv abs](https://arxiv.org/abs/2404.13288)
- A US DOT / UTC project report on "Low-cost Real-Time Learning-based Localization" covers LocalINN and PoseINN. It claims "within 0.25 m for city-scale maps" and ">150 Hz", and plans real-AV evaluation with the Autoware Foundation for 2024–25. These are self-reported project claims, not peer reviewed. — [TRID record](https://trid.trb.org/View/2440024), [ROSAP report DS1](https://rosap.ntl.bts.gov/view/dot/85745/dot_85745_DS1.pdf), [ROSAP 78719](https://rosap.ntl.bts.gov/view/dot/78719/dot_78719_DS1.pdf)
- The ROSAP report says "comparable or superior accuracy to particle filter". This is stronger wording than the arXiv paper's "comparable at slow speed, better at high speed". — [ROSAP 78719](https://rosap.ntl.bts.gov/view/dot/78719/dot_78719_DS1.pdf)

**IR-MCL (Kuang, Chen, Behley, Stachniss et al., Univ. Bonn; arXiv 2210.03113; IEEE RA-L 2023)**
- Learns a Neural Occupancy Field (NOF), an MLP from (x,y) to occupancy probability. For each particle, a synthetic 2D scan is rendered from the NOF and compared with the real scan to weight the particle. The estimator is a standard MCL using the same odometry motion model as the baselines. — [arXiv PDF](https://arxiv.org/pdf/2210.03113), [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)

**LocNDF (Wiesmann et al., Univ. Bonn; IEEE RA-L vol. 8 no. 8, pp. 4999–5006, 2023, DOI 10.1109/LRA.2023.3291274)**
- Learns a neural distance field from lidar beams, NeRF-inspired, supervised by points sampled along the beams. Scan registration and particle-filter global localization run directly on the field. — [paper PDF](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/wiesmann2023ral-icra.pdf), [GitHub](https://github.com/PRBonn/LocNDF)

**ENM-MCL (Kuang, Pan, Zhong, Wiesmann, Behley, Stachniss; ICRA 2025; arXiv 2503.23480)**
- An implicit neural map (positional plus directional features) and a lightweight network predict a non-projective SDF and a direction-aware projective distance. This serves as the observation model inside conventional MCL. — [GitHub](https://github.com/PRBonn/enm-mcl), [arXiv HTML](https://arxiv.org/html/2503.23480)

**Differentiable particle filters**
- DPF (Jonschkowski, Rastogi, Brock, RSS 2018) learns motion and measurement models and trains end-to-end by backpropagating through the filter. The authors claim better explainability and generalization than LSTMs. — [RSS proceedings](https://m.roboticsproceedings.org/rss14/p01.html), [arXiv 1805.11122](https://arxiv.org/abs/1805.11122v2), [code](https://github.com/tu-rbo/differentiable-particle-filters)
- PF-net (Karkus, Hsu, Lee, CoRL 2018) encodes the system model and PF in one recurrent network. It targets visual localization against a schematic 2D floor map. In simulation it beat other learned architectures and a model-based baseline. — [PMLR](https://proceedings.mlr.press/v87/karkus18a.html), [arXiv](https://arxiv.org/pdf/1805.08975v2)
- Chen & Li survey (arXiv 2302.09639, 2023) reviews DPF dynamic and measurement models, proposals, objectives and differentiable resampling. Vision-based localization is its key robotics application. — [arXiv](https://arxiv.org/abs/2302.09639v2)
- A 2023 survey on global LiDAR localization states that "LiDAR-based particle filter is quite mature and there is no LiDAR-based DPF currently." — [arXiv 2302.07433](https://arxiv.org/pdf/2302.07433)

**Learned 2D scan matching, loop closure and odometry**
- Li et al., "Deep learning for 2D scan matching and loop closure" (IROS 2017, Univ. Adelaide) uses a ConvNet loop detector plus a scan-matching ConvNet for verification and relative pose. — [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/8202236), [Adelaide repository](https://digital.library.adelaide.edu.au/items/870f1756-432b-419c-a4af-fdc83da147b1)
- Valente, Joly, de La Fortelle (arXiv 1902.08536, 2019) is a recurrent CNN (CNN plus LSTM) that does odometry from 2D scans only. Rotation is pre-trained as classification, then refined by regression. — [arXiv PDF](https://arxiv.org/pdf/1902.08536)

**Pose regression from lidar**
- MoLi-PoseNet (IEEE Sensors Journal, 2024) does deep pose regression trained on synthetic LiDAR scans simulated in a 3D building model. It is a pure network at run time. — [ResearchGate](https://www.researchgate.net/publication/379975073_MoLi-PoseNet_Model-based_indoor_relocalization_using_deep_pose_regression_from_synthetic_LiDAR_scans), [AMiner](https://www.aminer.org/pub/662331bb13fb2c6cf670367c/moli-posenet-model-based-indoor-relocalization-using-deep-pose-regression-from-synthetic)

### Inferences
- Methods split cleanly into three families: (a) network-in-filter (IR-MCL, LocNDF, ENM-MCL: learned map/observation model, classical MCL); (b) network plus a light filter (Local_INN plus EKF); (c) pure network (pose regression, learned odometry). Family (a) changes the least relative to a classical PF and has the strongest accuracy evidence.
- Local_INN's dependence on the previous-pose zone makes it a tracking method with a learned observation, not a stateless regressor. Its global mode is a multi-hypothesis tracker, similar to a coarse PF.

### Gaps
- No 2D-lidar DPF (Jonschkowski or PF-net style) was found, consistent with the 2023 survey. Some unpublished or later work may exist.
- No 2D-specific "learned sensor model for MCL" papers were found beyond the Bonn neural-field line (for example, learned likelihood networks replacing beam or likelihood-field models). This was not searched exhaustively.

---

## Q2. Inputs and motion fusion (scan only, odometry, IMU)

### Takeaway
None of the 2D learned methods fuses the IMU. Odometry enters either through a classical MCL motion model (Bonn methods) or through an EKF with a bicycle model (Local_INN). Learned-odometry networks use scans only.

### Cited Findings
- Local_INN uses one 270-beam scan (270° FoV, matching the Hokuyo) plus the rounded previous pose. Odometry is fused only in the optional EKF with a kinematic bicycle model. — [PDF](https://arxiv.org/pdf/2209.11925)
- In IR-MCL, all compared methods use the same motion model and odometry readings as controls, so the differences come only from the observation model. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- ENM-MCL works within the conventional MCL framework (odometry motion model). — [GitHub](https://github.com/PRBonn/enm-mcl)
- Valente et al. estimate odometry purely from sequences of 2D scans, positioned "in systems where no wheel encoder data is provided". — [arXiv PDF](https://arxiv.org/pdf/1902.08536)

### Inferences
- For the target car (VESC plus IMU), any of these methods would need the user's own fusion layer. The Local_INN EKF pattern (network pose plus covariance as a measurement) is the simplest to retrofit.

### Gaps
- No learned 2D method found that handles scan motion distortion (deskewing) at high speed. None of the papers discusses it.

---

## Q3. Map representation

### Takeaway
Maps are either neural weights per environment (Local_INN, IR-MCL, LocNDF, ENM-MCL) or a database of learned descriptors (loop-closure and place-recognition networks). All the neural-map methods train one network per map.

### Cited Findings
- Local_INN stores the map in INN weights. Training data are 100k pose–scan pairs from uniformly sampling [x,y,θ] on the drivable area of an existing occupancy map (built with slam_toolbox) and ray-casting with a 2D lidar simulator. "We … train a separate network for each map." The forward path can reconstruct the map, with "some losses in high spatial-frequency information at hard corners". — [PDF](https://arxiv.org/pdf/2209.11925)
- IR-MCL's NOF is trained per scene from recorded scans with accurate poses. Its memory is 1.96 MB vs. 4 MB for an AMCL grid, about half an occupancy grid. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- LocNDF is a neural distance field trained from lidar beams. — [paper PDF](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/wiesmann2023ral-icra.pdf)
- ENM-MCL is an implicit neural map with positional and directional features. — [GitHub](https://github.com/PRBonn/enm-mcl)

### Inferences
- Local_INN's training is fully synthetic from an occupancy grid, so the user still builds a classical map first. The network replaces the run-time map lookup, not mapping.

### Gaps
- Exact network and map size of Local_INN in MB was not found.

---

## Q4. Global localization / kidnapping and ambiguity handling

### Takeaway
Local_INN has a multi-hypothesis global localization mode with reported success rates after 10 scans. It is weakest in symmetric corridors, which is relevant to self-similar race tracks. The Bonn neural-field MCLs inherit PF global localization and outperform AMCL on success rate in an indoor office dataset, but need 80k–100k particles at 0.5–4 Hz during initialization.

### Cited Findings
- Local_INN Algorithm 1 tracks a set of zone hypotheses with weights 1/‖forward(x̂) − scan‖₁ and redistributes latent samples by weight. Results at iteration 10, over 2k random starts per map — [PDF](https://arxiv.org/pdf/2209.11925):
  - Race Track (sim): Converged 79.5%, Tracking (correct pose within top 5) 99.5%, error 0.075 m / 0.274°
  - Hallway (real): Converged 66.4%, Tracking 91.1%, error 0.258 m / 0.538°. The authors note slower convergence in this "highly symmetrical environment".
  - Outdoor (real): Converged 98.5%, Tracking 100%, error 0.049 m / 0.911°
  - (3D lidar: Mulran 93.5/95.0%, Apollo 82.5/83.0%)
- Local_INN's multimodality comes from z-sampling within a zone condition plus multiple zone hypotheses. Without a correct zone, the reverse path is ambiguous by design. — [PDF](https://arxiv.org/pdf/2209.11925)
- IR-MCL initialization uses 100,000 particles at about 1.2 Hz (Quadro RTX 5000). — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- ENM-MCL global localization success over 5 runs × 5 sequences: ENM-MCL 100% on all; IR-MCL 100/60/100/100/100%; LocNDF 60/80/100/60/0%; AMCL 40/100/0/0/0%. ENM-MCL converges in about 3.6 s on seq 1, where occupancy-grid methods are slow because the offices look alike. — [arXiv HTML](https://arxiv.org/html/2503.23480)
- Li et al. 2017: loop detection ConvNet reaches 98.2% accuracy. Adding scan-matching ConvNet verification cuts false positives to about 0.001%. — [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/8202236) (figures as relayed by search snippet of the abstract)

### Inferences
- On a self-similar track, Local_INN's "Converged" rate (66% in a symmetric hallway) suggests it would need the same tie-breaking tools as a PF: more scans, odometry consistency, or a start-line prior.

### Gaps
- Learned 2D-lidar place recognition descriptors (single-plane 2D scans, not 3D projected to BEV) remain thin in the literature. The searches mainly returned 3D/BEV methods (BEVPlace++, DSC, 2D projections of 3D lidar for foundation models). No 2D-specific learned descriptor with benchmarks was verified. — e.g., [BEVPlace++](https://arxiv.org/pdf/2408.01841), [Polar Perspectives 2025 (3D→2D projections)](https://arxiv.org/html/2512.02897)

---

## Q5. Map / environment changes, dynamic objects, sim-to-real gap

### Takeaway
All neural-map methods require retraining when the map changes, and none evaluates robustness to environment change. Local_INN shows that training on simulated scans from a SLAM map transfers to a real F1TENTH Hokuyo. That transfer is positive evidence for sim-to-real, but only on 2 small real maps.

### Cited Findings
- Local_INN trains on simulated scans and tests on real lidar data in the indoor hallway and outdoor maps. One network per map. — [PDF](https://arxiv.org/pdf/2209.11925)
- IR-MCL needs per-environment training with accurate poses. It does not evaluate map changes. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- ENM-MCL does not evaluate environmental changes. Evaluation uses a single in-house dataset (YouBot plus UTM-30LX, offices, kitchen, corridor). — [arXiv HTML](https://arxiv.org/html/2503.23480)
- Valente et al. note that moving obstacles cause errors for classical scan matching, but they do not evaluate learned robustness explicitly. Data are a "simulated" 2D lidar made by extracting one Velodyne layer from KITTI. — [arXiv PDF](https://arxiv.org/pdf/1902.08536)
- PoseINN also trains "for a given scene" from synthetic renders. — [arXiv abs](https://arxiv.org/abs/2404.13288)

### Inferences
- For maps that change between sessions, Local_INN-style retraining is cheap in principle: generate 100k ray-cast pairs from the new grid and train 600 epochs. Wall-clock time was not reported (see Gaps). Changes that are absent from the training map (cones, people) are untested for every method.

### Gaps
- No method reports training wall-clock time for 2D maps, which is a key number for between-session retraining.
- No study of dynamic objects or partial map change for any learned 2D localizer was found.

---

## Q6. Compute cost and rate (embedded), training cost and data

### Takeaway
Local_INN is the only method measured on embedded hardware: 270 Hz with TensorRT on a Jetson Xavier NX vs. 45 Hz for a GPU PF configured for the same latency. The Bonn methods were measured on a desktop Quadro RTX 5000. ENM-MCL is the only one fast enough for 40 Hz tracking there (180–250 Hz), while IR-MCL and LocNDF are too slow.

### Cited Findings
- Local_INN on Jetson Xavier NX, latency only (other latencies excluded): Online PF (GPU-accelerated, rangelibc-style ref [39]) 45 Hz; Local_INN PyTorch 48 Hz; Local_INN + TensorRT 270 Hz. — [PDF](https://arxiv.org/pdf/2209.11925)
- Local_INN training: 100k pairs per map, batch size 500, learning rate 1e-3 decaying exponentially to 5e-5 over 600 epochs. — [PDF](https://arxiv.org/pdf/2209.11925)
- PoseINN on Jetson Xavier NX runs at 154 Hz with batches of 50 z samples, vs. a 45 Hz online PF. — [arXiv PDF 2404.13288](https://arxiv.org/pdf/2404.13288) (as relayed by search snippet)
- IR-MCL (Quadro RTX 5000): 1.2 Hz init (100k particles), 27 Hz tracking (5k particles). Training: Adam, batch 1024 rays, 256 samples per beam, 32 epochs. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- ENM-MCL vs. others (same GPU), from Table II — [arXiv HTML](https://arxiv.org/html/2503.23480):
  - IR-MCL: init 1.2 Hz, tracking 27.0 Hz, average 9.1 Hz
  - LocNDF: init 0.5 Hz (100k particles), tracking 2.8 Hz (10k), average 2.1 Hz
  - ENM-MCL: init 4.0 Hz (80k particles), tracking 250 Hz (1k), average 180.2 Hz. The text says 180.2 fps for tracking, which is internally inconsistent with the table.
  - ENM-MCL training: 5,000 iterations, batch 2,048 rays.
- Li et al. 2017 process 6000 scan pairs per second on a GTX1080. — [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/8202236) (via search snippet)
- Valente et al. take 0.015 s per frame on a CPU (2.6 GHz i5, no GPU) and 0.001 s per frame on a GTX 1060. — [arXiv PDF](https://arxiv.org/pdf/1902.08536)

### Inferences
- The Local_INN "PF baseline" was deliberately configured to about 45 Hz on the Jetson NX. A CPU PF on a modern x86 or Orin may do better, so the latency gap is setup-specific.

### Gaps
- No Jetson numbers exist for IR-MCL, LocNDF or ENM-MCL.

---

## Q7. Reported accuracy (numbers, datasets, vehicles, speeds), vs. a PF baseline

### Takeaway
The main high-speed evidence is Local_INN at 5 m/s on an F1TENTH car. Local_INN+EKF beats the 45 Hz online PF at 5 m/s on two of three maps. At 1 m/s the PF is equal or better on the real maps. Ground truth itself is an offline PF, which limits how strong the claims can be. The Bonn methods report 2–12 cm and below 1.6° indoors at robot-arm-base speeds (YouBot), with AprilTag ground truth.

### Cited Findings
**Local_INN, Table I (mean ± std; ground truth = offline full-scan PF on desktop; "Race Track" is simulation only)** — [PDF](https://arxiv.org/pdf/2209.11925)

Note: the table was reconstructed from PDF text extraction (rows were read column by column), so it should be checked against the PDF before quoting.

| Condition | Race Track (sim) xy m / θ° | Hallway (real) xy / θ | Outdoor (real) xy / θ |
|---|---|---|---|
| Online PF 1 m/s | 0.045±0.058 / 0.400±0.512 | 0.039±0.066 / 0.482±0.808 | 0.013±0.018 / 0.358±0.456 |
| Local_INN 1 m/s | 0.050±0.102 / 0.201±0.532 | 0.196±0.433 / 0.528±0.792 | 0.034±0.047 / 0.924±1.130 |
| + EKF | 0.039±0.077 / 0.182±0.464 | 0.093±0.139 / 0.536±0.797 | 0.034±0.047 / 0.917±1.129 |
| + TensorRT | 0.039±0.076 / 0.177±0.443 | 0.104±0.159 / 0.547±0.802 | 0.033±0.046 / 0.930±1.142 |
| Online PF 5 m/s | 0.139±0.168 / 1.463±2.107 | 0.071±0.117 / 0.943±1.738 | 0.033±0.047 / 0.940±1.371 |
| Local_INN+EKF 5 m/s | 0.034±0.056 / 0.133±0.284 | 0.100±0.147 / 0.565±0.900 | 0.032±0.046 / 0.915±1.130 |

- The authors explain that Local_INN errors "do not increase with vehicle speed" while PF errors do, because Local_INN "does not directly rely on the smoothness of the state's history, but only … the zoning". Their headline claim is "errors as low as 0.032 m and 0.915°, while running 270 Hz on an embedded platform". — [PDF](https://arxiv.org/pdf/2209.11925)
- 3D extension (range images), RMS xy m / θ°: Mulran in-session 0.29/0.24, out-of-session 1.41/1.00. Apollo in-session 0.50/0.26, out-of-session 1.22/0.53. Chen et al. baselines are 0.83/3.14 (Mulran) and 0.57/3.40 (Apollo). — [PDF](https://arxiv.org/pdf/2209.11925)
- IR-MCL (IPBLab, YouBot + Hokuyo UTM-30LX, AprilTag ground truth): location RMSE 5.13 / 5.53 / 4.59 / 11.54 / 6.33 cm and yaw 1.05 / 0.81 / 0.65 / 1.56 / 1.47° on seq 1–5. It was the only method in its paper that did not fail on any sequence. NOF range-prediction error is 0.20 m vs. 0.33 m for grid ray casting on Fr079. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- ENM-MCL (same dataset), location cm / yaw°: seq1 1.96/0.41 (AMCL 12.24/2.08), seq2 4.18/0.60 (AMCL 10.28/0.86), seq3 3.05/0.74, seq4 5.82/0.97, seq5 2.40/0.54. AMCL fails on seq 3–5. LocNDF is slightly better on seq 2 location (4.06 cm). — [arXiv HTML](https://arxiv.org/html/2503.23480)
- Valente et al. (KITTI, one Velodyne layer as a simulated 2D lidar, test seq 05/07) beat a mono-camera DL odometry and are "slightly worse" than a 3D-lidar DL odometry, with a 0.49% drift-score difference. Average absolute per-frame errors are 0.05° and 0.02 m, with errors up to 0.4° and 0.2 m. No direct ICP or classical scan-matching numbers are given. — [arXiv PDF](https://arxiv.org/pdf/1902.08536)
- Valente et al. state that the learned scan-matching results of Li et al. 2017 are "still very inaccurate compared to classic methods". — [arXiv PDF](https://arxiv.org/pdf/1902.08536)
- MoLi-PoseNet reports "meter-level" relocalization accuracy in large indoor environments. Its predecessor (Zhao et al., ISPRS 2020) reports 1.9 m / 8.7° on real data. — [AMiner](https://www.aminer.org/pub/662331bb13fb2c6cf670367c/moli-posenet-model-based-indoor-relocalization-using-deep-pose-regression-from-synthetic), [ISPRS 2020](https://isprs-archives.copernicus.org/articles/XLIII-B1-2020/541/2020/)

### Inferences
- Local_INN's 5 m/s PF degradation is against a PF capped at about 45 Hz with a specific configuration. The comparison does not show that a well-tuned PF (for example, one with a high particle count on a stronger CPU, or a different motion model) degrades the same way.
- Pure pose regression (meter level) and learned odometry (worse than classical scan matching) are not competitive with PF or scan matching for racing-grade accuracy (a few cm).

### Gaps
- No Local_INN results above 5 m/s, and no head-to-head with an independent PF implementation by another group.
- No numbers for learned 2D localization from other F1TENTH groups (for example, ForzaETH or TUM) were found within the search budget.

---

## Q8. Uncertainty output and calibration

### Takeaway
Local_INN and PoseINN produce a covariance by latent sampling, and it is used in an EKF. Calibration was not evaluated quantitatively. The MCL-based neural-map methods inherit particle-cloud uncertainty.

### Cited Findings
- Local_INN: "we sample latent vector z and calculate a batch of inferred poses. We can use the covariance of each batch as the confidence." It is used as the EKF measurement covariance. — [PDF](https://arxiv.org/pdf/2209.11925)
- PoseINN uses 50 z samples per batch for uncertainty estimation at 154 Hz. — [arXiv 2404.13288](https://arxiv.org/pdf/2404.13288) (search snippet)

### Gaps
- No calibration study (NEES, coverage) was found for any learned 2D localizer.

---

## Q9. Degeneracy handling, high-speed behaviour, motion distortion

### Takeaway
Degeneracy appears only indirectly, in symmetric-hallway global-localization rates and in failure counts. No learned 2D method addresses motion distortion. The high-speed evidence is limited to Local_INN at 5 m/s.

### Cited Findings
- Local_INN converges more slowly in the symmetric hallway (66.4% converged at iteration 10). Its error does not grow from 1 to 5 m/s. — [PDF](https://arxiv.org/pdf/2209.11925)
- Valente et al. dropped KITTI seq 01 (highway) because the 2D layer detected almost no obstacles, "making it impossible for the network to predict the odometry". This is a feature-poor degeneracy failure. — [arXiv PDF](https://arxiv.org/pdf/1902.08536)

### Gaps
- No learned method was found that handles long straight degenerate corridors explicitly (for example, an anisotropic covariance in the degenerate direction). This is the most relevant case for straights on race tracks.

---

## Q10. Open source, license, maturity

### Takeaway
The Bonn neural-field MCL code is public: ENM-MCL is MIT-licensed, while the IR-MCL and LocNDF licenses were not verified. No public Local_INN code repository was found. All of these are research prototypes in Python/PyTorch, and none is a ROS 2 product.

### Cited Findings
- IR-MCL: https://github.com/PRBonn/ir-mcl. The paper does not state a license. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2210.03113)
- LocNDF: https://github.com/PRBonn/LocNDF, tested on Ubuntu 20.04 / Python 3.9, includes a 2D MCL pipeline with pretrained models. — [GitHub](https://github.com/PRBonn/LocNDF)
- ENM-MCL: https://github.com/PRBonn/enm-mcl, MIT license, Ubuntu 22.04 / Python 3.10 / PyTorch 2.6 / CUDA 11.8. — [GitHub](https://github.com/PRBonn/enm-mcl)
- DPF (Jonschkowski): https://github.com/tu-rbo/differentiable-particle-filters — [search result / RSS](https://m.roboticsproceedings.org/rss14/p01.html)
- Local_INN: the arXiv page links no repository, and none was found by searching. — [arXiv abs](https://arxiv.org/abs/2209.11925)
- PoseINN: the arXiv page links no code. — [arXiv abs](https://arxiv.org/abs/2404.13288)

### Inferences
- Maturity ranking for possible adoption: ENM-MCL (MIT, ICRA 2025, fast tracking) > IR-MCL / LocNDF (public but slow) > Local_INN (best F1TENTH fit, no public code, arXiv only, so it would need reimplementation).

### Gaps
- Licenses of the IR-MCL and LocNDF repos were not checked.
- Whether Local_INN was later published at a peer-reviewed venue, or has unlisted code, could not be confirmed.
