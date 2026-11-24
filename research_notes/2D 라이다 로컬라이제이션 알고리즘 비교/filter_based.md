# Filter-based (Monte Carlo / particle filter, EKF/UKF) 2D lidar localization on a static map, with an F1TENTH focus

Scope: MCL, AMCL (ROS 1 / nav2), KLD-sampling, Augmented MCL, MIT racecar particle_filter + rangelibc/CDDT, SynPF (ForzaETH), TUM high-speed AMCL, and EKF-type fusion of a map-based pose. Notes compiled 2026-11-11.

Source status. Primary sources fetched and read this session: the CDDT paper PDF (arXiv 1705.01167), the MIT `particle_filter.py` source and `localize.launch`, nav2 `amcl_node.cpp` (main branch), the SynPF paper (arXiv 2401.07658v3), the ForzaETH race stack paper (arXiv 2403.11784, partial), the ForzaETH particle_filter README, the Local_INN PDF (arXiv 2209.11925) and the F1TENTH survey (arXiv 2402.18558v2).
- **[BK]** marks facts from background knowledge of the classic papers and the ROS 1 amcl wiki. These pages were not fetched this session: wiki.ros.org returned a bot-block page, and docs.nav2.org/configuring-amcl returned 404. The URLs given for them are the canonical locations. Check [BK] items before quoting them in a final report.

---

## 1. Estimator type, resampling and particle-set sizing

### Takeaway
Every method here is a sequential importance-resampling particle filter over (x, y, θ). They differ in how they choose the particle count:
- **Fixed count:** MIT PF and SynPF. MIT PF uses 4000 by default and resamples multinomially every update.
- **Adaptive count:** AMCL uses KLD-sampling with min/max bounds (nav2 default 500–2000) and adds random particles in proportion to short-term vs long-term likelihood (Augmented MCL).

### Cited Findings
- **MCL (Dellaert, Fox, Burgard, Thrun, ICRA 1999)** represents the belief by samples. It propagates them with the motion model, weights them by the sensor likelihood and resamples. It was proposed as a cheaper, multimodal alternative to grid (Markov) localization and Kalman localization [BK] — [Dellaert et al. 1999](https://www.ri.cmu.edu/pub_files/pub1/dellaert_frank_1999_2/dellaert_frank_1999_2.pdf); textbook treatment in Probabilistic Robotics ch. 8 (Thrun, Burgard, Fox 2005) — [probabilistic-robotics.org](http://www.probabilistic-robotics.org/)
- **KLD-sampling (Fox, IJRR 2003)** sets the number of particles at each step from the number k of histogram bins of the state space that the samples occupy. The bound n ≈ (k−1)/(2ε)·{1 − 2/(9(k−1)) + sqrt(2/(9(k−1)))·z₁₋δ}³ keeps the KL divergence between the sample-based and true posterior below ε with probability 1−δ. The result is many particles during global localization and few during tracking [BK] — [Fox 2003, IJRR 22(12)](https://doi.org/10.1177/0278364903022012001)
- **nav2_amcl defaults**, from `amcl_node.cpp`:
  - particle set: `min_particles` 500, `max_particles` 2000, `pf_err` (KLD ε) 0.05, `pf_z` (KLD quantile) 0.99, `resample_interval` 1;
  - update gating: `update_min_d` 0.25 m, `update_min_a` 0.2 rad. The filter updates only after this much motion, or when forced.
  — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **ROS 1 amcl** has the same parameter names (`kld_err`, `kld_z`, `min_particles` 100, `max_particles` 5000 by default). It is described as implementing KLD-sampling MCL [BK] — [wiki.ros.org/amcl](https://wiki.ros.org/amcl)
- **MIT racecar particle_filter:**
  - Resampling is multinomial with replacement on every update (`np.random.choice(..., p=weights)`). There is no effective-sample-size check.
  - The particle count is fixed: `max_particles` 4000 in `localize.launch`.
  - Weights are tempered: each likelihood is raised to the power 1/`squash_factor` (2.2).
  — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py); [localize.launch](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/launch/localize.launch)
- **SynPF** is an MCL particle filter with a fixed `max_particles`. The README warns against 4000 ("odd CPU usage") and says 2000–3000 was tested safely. More particles give a smoother, more accurate estimate — [ForzaETH/particle_filter README](https://github.com/ForzaETH/particle_filter)
- **F1TENTH survey (2024) simulation study:**
  - The PF was tuned to 1000 particles. Error falls from about 10 cm at 50 particles to about 4 cm at 1000 particles (pure pursuit at a constant 2 m/s).
  - The update takes about 10 ms at 1000 particles.
  - With 200 particles, lap-completion rates fall sharply.
  — [Evans et al., arXiv 2402.18558](https://arxiv.org/html/2402.18558v2)

### Inferences
- With a fixed count and resampling every scan (MIT PF), particle diversity collapses faster when the likelihood is sharply peaked. The squash factor and heavy beam downsampling are its main defences against over-confidence.
- At 40 Hz on a track where the car is usually well localized, KLD would mostly sit at `min_particles`. For racing, a fixed 1000–3000 particles is the common practice.

### Gaps
- I found no racing-specific study comparing KLD-adaptive sizing with a fixed count.
- I could not confirm SynPF's exact resampling scheme (systematic vs multinomial, ESS gating) without reading its source.

---

## 2. Motion model inputs and noise parameters

### Takeaway
- **AMCL** consumes pose increments from the odom TF tree, using the "odometry motion model" of Probabilistic Robotics with α1–α4 (α5 for omni). nav2 provides only Differential and Omni models; there is no Ackermann model.
- **MIT PF** consumes odometry-message pose deltas and adds fixed-σ Gaussian noise.
- **SynPF** uses the "TUM" model, whose noise scales with rotation and translation, or an experimental kinematic-bicycle "arc" model.
- **IMU:** none of the localizers consume it directly. On ForzaETH it is fused upstream into the odometry by a robot_localization EKF.

### Cited Findings
- **nav2_amcl odometry input:** the node subscribes to no odometry topic. It looks up base→odom through TF at the scan timestamp and passes the pose change to the motion model.
  - Motion model: `robot_model_type` defaults to `nav2_amcl::DifferentialMotionModel`.
  - Noise: `alpha1`–`alpha5` all default to 0.2.
  — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **Meaning of the alphas** (sample_motion_model_odometry, Probabilistic Robotics Table 5.6) [BK]:
  - α1: rotation noise from rotation;
  - α2: rotation noise from translation;
  - α3: translation noise from translation;
  - α4: translation noise from rotation;
  - α5: strafe noise, omni only.
  - ROS 1 amcl offers `odom_model_type` diff, omni, diff-corrected and omni-corrected. The "-corrected" variants fix a known bug in the original model and need much smaller alphas.
  — [wiki.ros.org/amcl](https://wiki.ros.org/amcl); [probabilistic-robotics.org](http://www.probabilistic-robotics.org/)
- **MIT PF:** `odomCB` computes the x/y change in the previous car frame plus Δθ from successive odometry poses (`/vesc/odom`).
  - Prediction: `motion_model` rotates the delta into each particle's frame and adds independent Gaussian noise, σx 0.05, σy 0.025, σθ 0.25 (`motion_dispersion_*`).
  - Odometry and lidar callbacks: `update()` runs from the odometry callback. The lidar callback only stores the latest scan.
  — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py)
- **SynPF motion models:**
  - The paper argues that the differential-drive baseline produces "unrealistically high angular uncertainties at high speed". SynPF instead adopts the TUM PF motion model, which accounts for reduced steering capacity at high longitudinal speed.
  - The README lists `motion_model: tum`, with `alpha_1`–`alpha_4` and `lam_thresh`, and `arc`, an experimental kinematic-bicycle arc model not covered in the paper.
  — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3); [README](https://github.com/ForzaETH/particle_filter)
- **ForzaETH odometry input to SynPF/Cartographer:**
  - Wheel odometry comes from VESC ERPM plus the commanded steering angle.
  - A robot_localization EKF (3D point-mass model, `two_d_mode`) at 50 Hz fuses it with the IMU. It fuses angular velocity, heading and the wheel twist, but not IMU linear acceleration, which was too noisy.
  - Lateral velocity is assumed to be zero, so the EKF models no lateral slip.
  — [Baumann et al., ForzaETH Race Stack, arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **TUM (Stahl, Wischnewski, Betz, Lienkamp 2019)** extended ROS 1 AMCL for high-speed use, modifying the motion update and the measurement step. It was validated on the Roborace DevBot. A Kalman filter fuses LIDAR-PF and GPS estimates in parallel — [E3S Web Conf. 95, 04002 (2019)](https://www.e3s-conferences.org/10.1051/e3sconf/20199504002); [TUM portal](https://portal.fis.tum.de/en/publications/ros-based-localization-of-a-race-vehicle-at-high-speed-using-lida/)

### Inferences
- For an Ackermann car, the diff/omni AMCL models are only an approximation. Their noise grows with Δθ and Δtrans, but they cannot represent the speed-dependent turning limit that the TUM model exploits.
- Gyro yaw rate is the most valuable IMU signal for any of these filters, because wheel-slip errors are mostly heading and longitudinal errors. It enters only by improving the odometry the PF consumes.

### Gaps
- The full TUM motion-model equations were not retrieved: the e3s PDF returned 403.
- I found no open-source PF that uses steering plus wheel speed as direct control inputs, apart from SynPF's experimental "arc" model.

---

## 3. Observation model, beam downsampling and max-range handling

### Takeaway
- **AMCL** defaults to the likelihood field: a precomputed distance transform, so no ray casting. It also offers the beam model and `likelihood_field_prob` with beam skipping.
- **MIT PF and SynPF** use the full four-component beam model. Its expected ranges come from rangelibc ray casting (CDDT/PCDDT/LUT/GPU ray marching), evaluated through a precomputed 2D table indexed by (measured, expected) range.
- **Beam selection:** MIT PF keeps every 18th beam. SynPF picks beams with the TUM "boxed" layout.

### Cited Findings
- **nav2 sensor model:**
  - Model and beams: `laser_model_type` "likelihood_field", `max_beams` 60, `laser_likelihood_max_dist` 2.0 m.
  - Ranges: `laser_max_range` 100 (−1 means use the scan's own value), `laser_min_range` −1.
  - Mixture weights: `sigma_hit` 0.2, `z_hit` 0.5, `z_rand` 0.5, `z_short` 0.05, `z_max` 0.05.
  - Beam skipping: `do_beamskip` false, `beam_skip_distance` 0.5, `beam_skip_threshold` 0.3, `beam_skip_error_threshold` 0.9.
  — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **Likelihood field (PR ch. 6.4):** p(z) = z_hit·N(dist-to-nearest-obstacle; σ_hit) + z_rand/z_max.
  - It ignores occlusion and has no "short" term.
  - Max-range readings are discarded. Readings outside the map get a fixed low probability [BK].
  - `likelihood_field_prob` (ROS 1 / nav2) skips beams that disagree with most particles, controlled by `beam_skip_*` [BK].
  — [probabilistic-robotics.org](http://www.probabilistic-robotics.org/); [wiki.ros.org/amcl](https://wiki.ros.org/amcl)
- **MIT PF beam model:** a table over (measured px, expected px) mixes four terms:
  - Gaussian hit: `z_hit` 0.75, `sigma_hit` 8 px;
  - short: `z_short` 0.01;
  - max-range spike: `z_max` 0.07;
  - uniform: `z_rand` 0.12.
  - Columns are normalized, and the table is uploaded to rangelibc (`rangelib_variant` 2).
  - Beams: every `angle_step` (18th) beam is kept. Max range is 10 m. Raw ranges are clipped only in the Python fallback path.
  — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py); [localize.launch](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/launch/localize.launch)
- **CDDT paper:** a beam-mode sensor model for the Hokuyo UST-10LX (270° FOV) with 61 rays per particle. The scan is downsampled "to reduce the number of ray casts … and to make the probability distribution over the state space less peaked". The paper exploits radial symmetry (casting θ and θ+π together), which cuts data-structure traversals by a third — [Walsh & Karaman, arXiv 1705.01167](https://arxiv.org/pdf/1705.01167)
- **SynPF beam layout and ray casting:**
  - "Boxed" beam layout: beams are chosen so that their intersections with a corridor of configurable aspect ratio are uniformly spaced. This puts more beams on the track ahead for the same beam count.
  - Expected ranges come from rangelibc, by GPU ray marching or a 3D (x, y, θ) lookup table.
  — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)
- **SynPF range methods** (README): `glt` (fastest CPU, memory-heavy), `pcddt` (low memory) and `rmgpu` (fastest with a GPU).
  - Sensor parameters: `z_hit`, `z_short`, `z_max`, `z_rand`, `sigma_hit`, `lambda_short`.
  - `max_range` can be up to about 25 m. Lower it, or raise `z_max`, for black tubes, which return no echo.
  — [README](https://github.com/ForzaETH/particle_filter)
- **CDDT accuracy cost:** discretizing θ costs little accuracy. Above about 100 θ bins, the median position and rotation error matches finer settings (motion-capture test, 5 min of driving) — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)

### Inferences
- **Beam model vs likelihood field:**
  - The beam model's "short" term explicitly absorbs readings that hit unmapped obstacles in front of a wall, such as other cars. The likelihood field instead treats such a reading as a point near some wall.
  - The likelihood field is smoother and cheaper but is not occlusion-aware. On narrow tracks it can match through walls.
- **Tempering:** heavy downsampling (≈60 beams), a squash factor or σ_hit inflation are all ad-hoc likelihood tempering. They are what keep a 40 Hz filter from over-confident collapse.

### Gaps
- The exact geometry parameters of the boxed layout and SynPF's beam count were not retrieved.
- I found no quantitative beam-model vs likelihood-field comparison on F1TENTH tracks.

---

## 4. Map representation

### Takeaway
All of these methods use a 2D occupancy grid (ROS `map_server` PGM/YAML, often built with Cartographer or slam_toolbox). The ray-casting PFs build accelerator structures on top of it: a distance transform, CDDT/PCDDT or a giant (x, y, θ) LUT.

### Cited Findings
- **Memory and precompute cost** (Basement map, i5-4590 CPU):

  | Method | Memory | Precompute |
  |---|---|---|
  | Bresenham line | 1.37 MB | 0.006 s |
  | Ray marching | 5.49 MB | 0.16 s |
  | CDDT | 6.34 MB | 0.067 s |
  | PCDDT | 4.07 MB | 2.2 s |
  | LUT | 296.63 MB | 15.3 s |

  Synthetic map: LUT 216 MB / 9.1 s; PCDDT 1.66 MB / 0.74 s. A 4000×4000 map would need over 6 GB for the LUT — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **Map updates:** "Unlike all methods considered other than Bresenham's Line algorithm, our method [CDDT] allows obstacles to be efficiently added or removed from the data structure without requiring full recomputation." PCDDT pruning, however, makes the zero-point set less predictable when the map changes — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **ForzaETH map source:** Cartographer builds the initial occupancy grid during free practice, and the same map is used to compute the global race line — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **nav2 map subscription:** `first_map_only` defaults to false, meaning AMCL accepts new maps on the topic — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)

### Inferences
- F1TENTH maps are small (tens of metres at 0.05 m per pixel), so the GLT/LUT memory cost is affordable and gives the fastest CPU queries.
- CDDT is the only accelerator that supports cheap incremental map edits. That matters if the map changes between sessions.

### Gaps
- None significant.

---

## 5. Global localization and kidnapped-robot recovery

### Takeaway
- **AMCL:** global initialization by a service call, plus Augmented-MCL random-particle injection. Injection is disabled by default in nav2 (α_slow = α_fast = 0).
- **MIT PF:** global init on start or on a clicked point, but no automatic recovery. The CDDT paper's own tests reset the filter manually from motion capture when it diverged.
- **SynPF:** no automatic recovery mechanism documented.

### Cited Findings
- **Augmented MCL (Probabilistic Robotics Table 8.3):**
  - It keeps a short-term and a long-term average of the measurement likelihood (w_fast, w_slow; α_fast ≫ α_slow).
  - During resampling, each particle is replaced by a random pose with probability max(0, 1 − w_fast/w_slow).
  - ROS 1 suggests values of 0.1 (fast) and 0.001 (slow) [BK].
  — [probabilistic-robotics.org](http://www.probabilistic-robotics.org/); [wiki.ros.org/amcl](https://wiki.ros.org/amcl)
- **nav2 recovery and global localization:**
  - `recovery_alpha_fast` 0.0 and `recovery_alpha_slow` 0.0, so injection is off by default.
  - The `reinitialize_global_localization` service (std_srvs/Empty) spreads particles uniformly over free cells with random headings.
  - `set_initial_pose` and `always_reset_initial_pose` exist as parameters.
  — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **MIT PF initialization:**
  - Particles start uniformly on free cells with uniform headings.
  - `/initialpose` reseeds around the given pose (σxy 0.5, σθ 0.4).
  - `/clicked_point` triggers global re-initialization.
  — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py)
- **CDDT experiment divergence handling:** "Our testing framework provided a ground truth pose to the particle filter when the particle distribution significantly diverged from the motion capture data. This solution to the kidnapped robot problem allowed us to test using extremely coarse θ discretizations… In practice, some form of global localization could be used to recover from divergences, such as in Mixture-MCL." — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **Particle count during global localization:** KLD-sampling exists largely to allow many particles there and few during tracking [BK] — [Fox 2003](https://doi.org/10.1177/0278364903022012001)

### Inferences
- **Self-similar tracks:** on tracks made of repeated hairpins and straights, global localization from scratch is genuinely multimodal. AMCL's cluster handling (publish the top-weight cluster) can lock onto a wrong mode.
- **Practical recovery for racing:** reinitialize locally around the last good pose rather than uniformly over the map.
- **Tuning Augmented MCL:** if enabled, it needs α tuning. Otherwise beam-likelihood drops caused by opponents can trigger spurious random injection.

### Gaps
- I found no published kidnapping or relocalization success-rate numbers for any F1TENTH PF.

---

## 6. Behaviour when the map differs from reality (changed objects, other cars)

### Takeaway
- **Handled implicitly:** the robust mixture terms (z_short, z_rand, z_max) and beam downsampling absorb some unmapped returns. AMCL's optional beam skipping discards beams that most particles disagree with.
- **Not provided:** dynamic-object filtering or map-change detection in any of the racing PFs reviewed.
- **ForzaETH workaround:** they rebuild the map each event during free practice.

### Cited Findings
- **Beam model terms:** the "short" component exists specifically to model unexpected objects in front of the mapped obstacle (people, other robots). The uniform term covers unexplained noise [BK] — [Probabilistic Robotics ch. 6.3](http://www.probabilistic-robotics.org/)
- **nav2 beam skipping:** `do_beamskip` (default false) skips beams whose likelihood is low for more than `beam_skip_threshold` (0.3) of particles. If more than `beam_skip_error_threshold` (0.9) of beams would be skipped, it falls back to using all beams — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp) (threshold semantics [BK], [wiki.ros.org/amcl](https://wiki.ros.org/amcl))
- **Black tubes:** the SynPF README recommends lowering `max_range` or raising `z_max` when black tubes (lidar-absorbing track boundaries) give missing returns — [README](https://github.com/ForzaETH/particle_filter)
- **Map refresh:** ForzaETH rebuild the map per event with Cartographer during free practice — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **Incremental map edits:** CDDT supports adding and removing obstacles without full recomputation, enabling online map correction — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)

### Inferences
- **Opponents:** an opponent car 1–3 m ahead occludes a large share of the boxed (forward-weighted) beams. The beam model's short term tolerates this better than a likelihood field.
- **Possible mitigation:** masking beams that hit detected opponents before the measurement update. No source documents this for the stacks reviewed.

### Gaps
- I found no quantitative evaluation of PF localization in head-to-head racing with occlusion by opponents, or under deliberate map changes.

---

## 7. Computational cost, update rate and particle counts on embedded hardware

### Takeaway
- **Jetson TX1, single thread, 40 Hz:** CDDT/PCDDT allow about 2400–2500 particles at 61 rays each, and a LUT about 8500.
- **Intel i5-10210U, no GPU:** SynPF's scan matching takes 1.25 ms. It uses roughly 30–50% less CPU than Cartographer, but runs at about 50 Hz vs Cartographer's 200 Hz.

### Cited Findings
- **Max particles at about 40 Hz** (Jetson TX1, single thread, 61 rays per particle, θ_disc 120):

  | Method | Max particles |
  |---|---|
  | BL | 400 |
  | RM | 1000 |
  | CDDT | 2400 |
  | PCDDT | 2500 |
  | LUT | 8500 |

  — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **Per-query times** (i5-4590, Basement map, random sampling): BL 0.97 µs, RM 0.21 µs, CDDT 0.16 µs, PCDDT 0.14 µs, LUT 0.19 µs.
  - Under grid sampling, CDDT gives a 10.8× speedup over BL.
  - Overall, CDDT is 6.8–14.8× faster than BL and 1.2–2.4× faster than RM. LUT is 1.1–3.4× faster than CDDT inside the PF, because a converged filter has good cache locality.
  - BL and RM runtimes depend strongly on location: fast in hallways, slow in open areas. CDDT and LUT are nearly constant-time, which matters for worst-case real-time budgets.
  — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **ForzaETH PF iterations/s** (i7-1165G7, as reported in the README):
  - PCDDT, "CDDT Optimized" variant: 15–25 ("most promising");
  - PCDDT variant 2 (default): 11–24;
  - RM: 11–14;
  - CDDT: 11–17;
  - GLT: 22–33 (memory-intensive).
  — [README](https://github.com/ForzaETH/particle_filter)
- **SynPF timing and CPU:**
  - Scan matching takes 1.25 ms on an Intel NUC i5-10210U with no GPU, using the lookup table — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)
  - Race stack: SynPF about 50 Hz, Cartographer about 200 Hz.
  - Time-trial stack CPU: 169.41% with SynPF vs 268.23% with Cartographer (of 800%). Head-to-head: 245.48% vs 295.96%.
  - State estimation's share of stack CPU: 55.34% with SynPF vs 67.48% with SLAM.
  — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **Jetson Xavier NX:** a GPU-accelerated PF (rangelibc `rmgpu`) ran at 45 Hz, vs Local_INN at 48 Hz in PyTorch and 270 Hz with TensorRT — [Zang et al., Local_INN, arXiv 2209.11925](https://arxiv.org/pdf/2209.11925)
- **Simulation:** about 10 ms per update with 1000 particles — [arXiv 2402.18558](https://arxiv.org/html/2402.18558v2)
- **Implementation notes:**
  - The MIT PF is Python/NumPy around C++ rangelibc, with optional CUDA (`rmgpu`) — [GitHub mit-racecar/particle_filter](https://github.com/mit-racecar/particle_filter)
  - nav2_amcl is C++ and single-threaded per update [BK].

### Inferences
- A Rust PF with a LUT/GLT or CDDT ray caster, about 2000 particles and about 60 beams fits easily in a 40 Hz budget on a modern ARM or x86 CPU.
- The NumPy/Python overhead of the MIT/SynPF code is a large part of their 11–33 iterations/s on an i7. The ray-cast core alone is far faster.

### Gaps
- I found no nav2_amcl timing on a Jetson Orin, nor any multi-threaded or SIMD PF benchmark for F1TENTH.

---

## 8. Reported accuracy

### Takeaway
Particle filters on F1TENTH cars achieve about 4–14 cm position error and about 0.4–1.5° heading error.
- Error grows with speed: Local_INN measured 4.5 cm at 1 m/s vs 13.9 cm at 5 m/s on a simulated track.
- Against motion capture, SynPF's error is worse than Cartographer's under good odometry. Under slip, SynPF is better.

### Cited Findings
- **SynPF vs Cartographer, real F1TENTH car** (10 laps each, top speed 7.6 m/s; nominal grip 26 N, slippery 19 N with taped tyres). Lateral error and scan alignment are proxy metrics, not ground truth:

  | Method | Odometry | Lap time | Lateral error | Scan alignment |
  |---|---|---|---|---|
  | Cartographer | high quality | 9.167 s | 6.864 cm | 69.36% |
  | Cartographer | low quality (slip) | 9.428 s | 11.432 cm | 61.71% |
  | SynPF | high quality | 9.184 s | 8.223 cm | 80.60% |
  | SynPF | low quality (slip) | 9.280 s | 7.686 cm | 79.92% |

  - From good to poor odometry, Cartographer's lateral error rises about 66.6%. SynPF's stays roughly constant; the paper states 6.9%.
  — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)
- **Motion-capture test** (about 4 m × 4 m, 1 min, odometry EKF + localizer):

  | Localizer | Position RMSE | s RMSE | d RMSE | ψ RMSE |
  |---|---|---|---|---|
  | Cartographer | 0.0535 m | 0.0729 m | 0.0408 m | 0.0284 rad |
  | SynPF | 0.1998 m | 0.0795 m | 0.0725 m | 0.0654 rad (≈3.7°) |

  - The authors caution that the small space is unrepresentative of real tracks.
  - Qualitatively, SynPF's pose is slightly less accurate with more jitter.
  - In a low-grip, wheel-spin case, Cartographer lost track and the car hit the barrier, while SynPF localized correctly on the same data.
  — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **Local_INN baseline on a 1:10 car** (Hokuyo 30LX, Jetson Xavier NX). The "online PF" is a GPU-accelerated rangelibc PF; ground truth is an offline full-scan PF:

  | Setting | Speed | xy error | θ error |
  |---|---|---|---|
  | Race track (sim) | 1 m/s | 0.045 ± 0.058 m | 0.400 ± 0.512° |
  | Race track (sim) | 5 m/s | 0.139 ± 0.168 m | 1.463 ± 2.107° |
  | Hallway (real) | 1 m/s | 0.039 m | 0.482° |
  | Hallway (real) | 5 m/s | 0.071 m | 0.943° |
  | Outdoor (real) | 1 m/s | 0.013 m | 0.358° |
  | Outdoor (real) | 5 m/s | 0.033 m | 0.940° |

  - "We see the error increase with the particle filter" as speed rises. Local_INN + EKF holds 0.034 m / 0.133° at 5 m/s on the race track.
  — [Zang et al., arXiv 2209.11925](https://arxiv.org/pdf/2209.11925)
- **CDDT θ discretization:** above about 100 θ bins, localization error is unaffected by the discretization (motion capture, 5 min of driving). The figure gives exact error values; I did not extract them from the plot text — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **Simulation particle-count study:** about 4 cm at 1000 particles, about 10 cm at 50 (2 m/s) — [arXiv 2402.18558](https://arxiv.org/html/2402.18558v2)
- **Full-size car (TUM group):** a 2022 survey reports 0.086 m mean absolute lateral error at 150 km/h using LiDAR maps. I could not confirm that this number comes from the 2019 AMCL paper rather than a later TUM localization paper — [Betz et al. survey, arXiv 2202.07008](https://arxiv.org/pdf/2202.07008)

### Inferences
- **Sim-to-real:** the PF's error growth with speed is consistent with the latency and motion-distortion effects in section 10. For the real car, PF accuracy measured at 1–2 m/s should not be extrapolated to 8 m/s.
- **Failure modes:** SynPF's advantage is graceful degradation under bad odometry, not peak accuracy.

### Gaps
- I found no ground-truth (motion-capture or RTK) evaluation of any F1TENTH PF at more than 5 m/s on a full-size track.

---

## 9. Covariance output and its quality

### Takeaway
- **nav2 AMCL** publishes the sample covariance of all particles (x, y, yaw blocks only) in `amcl_pose`.
- **MIT PF** publishes no covariance.
- **Consistency:** no source reviewed validates particle spread against actual error. With tempered likelihoods and a fixed motion noise, spread reflects tuning more than true uncertainty.

### Cited Findings
- **nav2 covariance:** the published covariance is the overall particle-set covariance, not that of the winning cluster. It fills the 2×2 x/y block and the yaw diagonal of the 6×6 matrix; other entries are zero, and nothing is published if values are NaN. The published pose is the mean of the highest-weight cluster — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **MIT PF pose estimate:**
  - The pose is the plain weighted mean `np.dot(particles.T, weights)`.
  - Heading is averaged linearly, not circularly, which can fail near ±π.
  - No covariance is computed or published.
  — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py)
- **Contrast with a learned localizer:** Local_INN uses the spread of sampled poses as its confidence and feeds it as the observation covariance of an EKF with a kinematic bicycle model. This is an explicit pose-plus-covariance fusion pattern — [arXiv 2209.11925](https://arxiv.org/pdf/2209.11925)

### Inferences
- **Mixed-cluster covariance:** because nav2 reports the full-set covariance while publishing the top cluster's mean, the covariance is inflated when a secondary cluster exists. That inflation is a useful ambiguity flag, but it does not match the mean's actual error.
- **Feeding a downstream EKF:** the PF covariance needs calibration, such as a scale factor fitted against ground truth.

### Gaps
- I found no published study of PF covariance consistency (NEES) for F1TENTH.

---

## 10. Degeneracy on featureless straights; high-speed behaviour, latency and scan deskew

### Takeaway
- **Straights:** no method reviewed has an explicit degeneracy detector. A PF degrades gracefully: particles spread along the straight according to motion noise, and the longitudinal error is corrected when features return.
- **Speed:** error grows with speed.
- **Deskew:** none of the reviewed PFs deskews the scan; each treats it as instantaneous.
- **Latency:** handled by TF-time lookup (AMCL) or ignored.

### Cited Findings
- **Corridor-like geometry:** SynPF's boxed layout puts more beams on the track ahead. It is the only explicit geometric choice aimed at long corridor-like tracks — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)
- **Speed sensitivity:** PF error rises from 0.045 m to 0.139 m and from 0.40° to 1.46° between 1 and 5 m/s on the simulated race track. The Local_INN authors attribute PF sensitivity to its reliance on "the smoothness of the state's history" — [arXiv 2209.11925](https://arxiv.org/pdf/2209.11925)
- **Diff-drive model at speed:** the differential-drive model inflates angular uncertainty at high speed, and the TUM model addresses this — [Lim et al. 2024](https://arxiv.org/html/2401.07658v3)
- **nav2 latency handling:** it uses the odom pose at the scan timestamp (TF lookup), with `transform_tolerance` 1.0 s, so the predicted prior is time-aligned to the scan. The map→odom transform then carries forward the high-rate odometry — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)
- **MIT PF timing:** the filter runs from the odometry callback using the latest stored scan, with no scan–odom time alignment — [particle_filter.py](https://raw.githubusercontent.com/mit-racecar/particle_filter/master/src/particle_filter.py)
- **Odometry slip:** the ForzaETH odometry EKF assumes zero lateral velocity, so lateral slip enters the PF as unmodelled motion — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **nav2 update gating:** at 8 m/s and 40 Hz the car moves 0.2 m per scan, close to the 0.25 m `update_min_d` threshold — [nav2 amcl_node.cpp](https://raw.githubusercontent.com/ros-navigation/navigation2/main/nav2_amcl/src/amcl_node.cpp)

### Inferences
- **Scan skew:** a Hokuyo at 40 Hz takes 25 ms per sweep. At 8 m/s that is up to 0.2 m of translation within one scan, and at a 3 rad/s yaw rate up to 4.3° of rotation. Ignoring this skew is likely a major part of the PF's speed-dependent error. Deskewing with odometry or IMU yaw rate is cheap.
- **Featureless straights:** with a beam model, the longitudinal likelihood is flat. Particle spread grows by motion noise (the α3 term), which is roughly correct behaviour.
- **Corner-exit risk:** if resampling every step with tempered weights and a fixed count leaves too few particles at the correct longitudinal position, the filter can snap to the wrong corner on self-similar tracks. Ensuring adequate longitudinal motion noise mitigates this.

### Gaps
- I found no source quantifying degeneracy or straight-line drift for an F1TENTH PF.
- No reviewed PF implementation deskews scans. This is unconfirmed for SynPF's source.

---

## 11. EKF/UKF localizers that fuse a map-based pose measurement

### Takeaway
- **Typical layering in F1TENTH stacks:** an EKF (robot_localization) fuses wheel odometry and IMU into a smooth odom frame. The map-based localizer (PF or Cartographer) then corrects the map→odom transform.
- **Explicit fusion examples:**
  - TUM fuses a LIDAR PF with GPS in a Kalman filter.
  - Local_INN fuses learned pose plus covariance in an EKF with a bicycle model.

### Cited Findings
- **ForzaETH odometry EKF:** robot_localization EKF at 50 Hz (VESC twist + IMU yaw rate and heading, `two_d_mode`, no IMU acceleration). Its output feeds SynPF or Cartographer — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **TUM fusion:** a parallel structure fuses LIDAR (AMCL-based) and GPS position estimates in a Kalman filter on a full-size race car — [Stahl et al. 2019](https://www.e3s-conferences.org/10.1051/e3sconf/20199504002)
- **Local_INN fusion:** an EKF uses a kinematic bicycle motion model, with the INN's pose and covariance as the observation. At 5 m/s it gives 0.034 m / 0.133° on the race track — [arXiv 2209.11925](https://arxiv.org/pdf/2209.11925)

### Inferences
- **Map-pose fusion EKF for this car:** an EKF/UKF that fuses a PF pose needs time-stamped measurements and a calibrated covariance (section 9), and should handle the PF's delayed output, for example by state augmentation or buffered replay.

### Gaps
- I found no published UKF localizer for F1TENTH specifically.

---

## 12. Open-source availability, licences and maturity (as of 2026-11)

### Takeaway
- **nav2_amcl:** the mature, maintained option (C++, ROS 2). It lacks an Ackermann motion model and has no ray-casting acceleration.
- **MIT particle_filter + rangelibc:** the de-facto F1TENTH baseline, but ROS 1 and Python 2/3-era.
- **SynPF (ForzaETH):** an MIT-licensed, racing-tuned fork inside the ForzaETH race stack.

### Cited Findings
- **nav2_amcl:** ros-navigation/navigation2, main branch, ROS 2. It provides DifferentialMotionModel, plus the omni variant [BK] — [GitHub](https://github.com/ros-navigation/navigation2/tree/main/nav2_amcl)
- **ROS 1 amcl:** part of ros-planning/navigation [BK] — [wiki.ros.org/amcl](https://wiki.ros.org/amcl)
- **MIT particle_filter:**
  - Range methods: `cddt` (default, low init time), `glt` (fastest on CPU, slow startup), `rmgpu` (fastest with CUDA).
  - The repo README states no licence.
  — [github.com/mit-racecar/particle_filter](https://github.com/mit-racecar/particle_filter)
- **rangelibc:** the C++ library from the CDDT paper, with Python wrappers — [Walsh & Karaman](https://arxiv.org/pdf/1705.01167)
- **SynPF:** github.com/ForzaETH/particle_filter, MIT licence. It uses a Python 3 fork of rangelibc and runs inside the race_stack Docker environment — [README](https://github.com/ForzaETH/particle_filter)
- **ForzaETH race stack:** github.com/ForzaETH/race_stack. Localization offers two mutually exclusive options, Cartographer or SynPF, chosen per event — [arXiv 2403.11784](https://arxiv.org/html/2403.11784)
- **Survey view (2024):** "the particle filter remains the most commonly used method due to its simplicity and robustness". Walsh et al. is cited as the standard implementation — [arXiv 2402.18558](https://arxiv.org/html/2402.18558v2)

### Inferences
- For a Rust port, the core components are small and well-specified:
  - motion model: TUM/bicycle model with the alphas;
  - beam model with a precomputed table;
  - LUT or CDDT ray casting;
  - systematic resampling;
  - circular-mean pose plus covariance.
- These are fixable shortcomings relative to MIT PF: linear heading mean, no covariance, no time alignment.

### Gaps
- I did not verify the race-stack code licence, SynPF's ROS 2 port status, or the TUM PF code availability.
- No search surfaced UNICORN-specific localizer details.
