//! `ParticleFiler` (`particle_filter.py`). One struct for both stacks: the odometry callback is
//! the only functional difference between them, selected by [`OdomModel`].

use crate::map::{OccupancyGrid, PfMapError};
use crate::params::{ParamError, PfParams, RangelibVariant};
use crate::range_lib::{AngleTable, Exec, RayMarching};
use crate::rng::PfRng;
use crate::sensor_model::{precompute, SensorModelParams};
use crate::utils::{map_to_world, MapInfo};

#[derive(Debug, thiserror::Error)]
pub enum PfError {
    #[error(transparent)]
    Param(#[from] ParamError),
    #[error(transparent)]
    Map(#[from] PfMapError),
    #[error("cannot build thread pool: {0}")]
    Threads(#[from] rayon::ThreadPoolBuildError),
    #[error("scan has {got} beams but the first scan had {expected}")]
    ScanLength { got: usize, expected: usize },
    #[error("scan has no beams")]
    EmptyScan,
}

/// How `odomCB` and `lidarCB` drive the filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OdomModel {
    /// unicorn-racing-stack: store the twist, integrate over the scan interval and update on every
    /// scan. No odometry is required to start.
    Velocity,
    /// creating_autonomous_car: body-frame deltas between odometry poses, update on every odometry
    /// message. Scans are only stored. Needs two odometry messages to start.
    PoseDelta,
}

/// Beam directions in the sensor model of variant 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrigMode {
    /// `cosf`/`sinf` per ray, bit-identical ranges to the original.
    Exact,
    /// Angle addition formula from tables, a few times faster; see the report for the measured
    /// differences. The default.
    Table,
}

/// The fields of `sensor_msgs/LaserScan` that `lidarCB` reads.
#[derive(Debug, Clone, Copy)]
pub struct ScanInput<'a> {
    pub stamp: f64,
    pub angle_min: f64,
    pub angle_max: f64,
    pub ranges: &'a [f32],
}

/// The fields of the `/pf/pose/odom` message.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PfOdom {
    /// `[x, y, yaw]`: base_link once [`ParticleFilter::set_base_to_laser`] was called, else laser.
    pub pose: [f64; 3],
    /// The 3x3 `np.cov` matrix, written over the first nine `pose.covariance` entries.
    pub covariance: [f64; 9],
    /// `pose.covariance` as published: [`Self::covariance`] in the first nine entries, or with
    /// `fix_pf_covariance` the x, y, yaw terms in rows and columns 0, 1, 5.
    pub pose_covariance: [f64; 36],
    pub speed: f64,
}

/// What one filter update publishes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PfUpdate {
    /// Expected laser pose in the map (`/pf/viz/inferred_pose`, map->laser TF).
    pub inferred_pose: [f64; 3],
    pub odom: Option<PfOdom>,
    /// True when `publish_tf` asks for the map->laser transform.
    pub publish_tf: bool,
}

pub struct ParticleFilter<R: PfRng> {
    params: PfParams,
    variant: RangelibVariant,
    odom_model: OdomModel,
    rng: R,
    exec: Exec,
    range_method: RayMarching,
    map_info: MapInfo,
    max_range_px: usize,
    inv_squash: f64,
    sensor_model_table: Vec<f64>,
    /// `(col, row)` of each permissible cell, in `np.where` order.
    permissible: Vec<(u32, u32)>,

    pub particles: Vec<[f64; 3]>,
    pub weights: Vec<f64>,
    inferred_pose: Option<[f64; 3]>,
    odometry_data: [f64; 3],
    current_speed: f64,
    current_angular: f64,
    last_scan_time: Option<f64>,
    last_pose: Option<[f64; 3]>,
    downsampled_angles: Vec<f32>,
    /// All decimated beam angles (the first scan's); `downsampled_angles` is this scan's subset
    /// when `fix_pf_skip_nan` leaves beams out.
    base_angles: Vec<f32>,
    angle_table: AngleTable,
    trig_mode: TrigMode,
    downsampled_ranges: Vec<f32>,
    full_beam_count: Option<usize>,
    lidar_initialized: bool,
    odom_initialized: bool,
    bl2laser: Option<(f64, f64, f64)>,
    iters: u64,
    degenerate_updates: u64,

    // Reused buffers.
    proposal: Vec<[f64; 3]>,
    cdf: Vec<f64>,
    queries: Vec<[f32; 3]>,
    ranges: Vec<f32>,
    obs_rows: Vec<usize>,
    obs_px: Vec<f32>,
}

impl<R: PfRng> ParticleFilter<R> {
    /// Equivalent of the constructor: loads the map, precomputes the sensor model, and spreads the
    /// particles with `initialize_global`.
    pub fn new(
        params: PfParams,
        odom_model: OdomModel,
        grid: &OccupancyGrid,
        rng: R,
        threads: usize,
    ) -> Result<Self, PfError> {
        let variant = params.validate()?;
        let max_range_px = (params.max_range / grid.info.resolution) as usize;
        if max_range_px == 0 {
            return Err(ParamError::OutOfRange("max_range").into());
        }
        let mut range_method = RayMarching::from_grid(grid, max_range_px as f32)?;
        let table = precompute(
            &SensorModelParams {
                z_short: params.z_short,
                z_max: params.z_max,
                z_rand: params.z_rand,
                z_hit: params.z_hit,
                sigma_hit: params.sigma_hit,
            },
            max_range_px,
        );
        if params.rangelib_variant > 0 {
            range_method.set_sensor_model(&table, max_range_px + 1);
        }
        let mut permissible = Vec::new();
        for row in 0..grid.height {
            for col in 0..grid.width {
                if grid.data[row * grid.width + col] == 0 {
                    permissible.push((col as u32, row as u32));
                }
            }
        }
        if permissible.is_empty() {
            return Err(PfMapError::NoFreeSpace.into());
        }
        let n = params.max_particles;
        let inv_squash = 1.0 / params.squash_factor;
        let exec = Exec::with_threads(threads)?;
        let mut filter = Self {
            variant,
            odom_model,
            exec,
            range_method,
            map_info: grid.info,
            max_range_px,
            inv_squash,
            sensor_model_table: table,
            permissible,
            particles: vec![[0.0; 3]; n],
            weights: vec![1.0 / n as f64; n],
            inferred_pose: None,
            odometry_data: [0.0; 3],
            current_speed: 0.0,
            current_angular: 0.0,
            last_scan_time: None,
            last_pose: None,
            downsampled_angles: Vec::new(),
            base_angles: Vec::new(),
            angle_table: AngleTable::default(),
            trig_mode: TrigMode::Table,
            downsampled_ranges: Vec::new(),
            full_beam_count: None,
            lidar_initialized: false,
            odom_initialized: odom_model == OdomModel::Velocity,
            bl2laser: None,
            iters: 0,
            degenerate_updates: 0,
            proposal: vec![[0.0; 3]; n],
            cdf: vec![0.0; n],
            queries: Vec::new(),
            ranges: Vec::new(),
            obs_rows: Vec::new(),
            obs_px: Vec::new(),
            params,
            rng,
        };
        filter.initialize_global();
        Ok(filter)
    }

    /// Selects how variant 2 computes beam directions.
    pub fn set_trig_mode(&mut self, mode: TrigMode) {
        self.trig_mode = mode;
    }

    pub fn params(&self) -> &PfParams {
        &self.params
    }

    pub fn sensor_model_table(&self) -> &[f64] {
        &self.sensor_model_table
    }

    pub fn max_range_px(&self) -> usize {
        self.max_range_px
    }

    pub fn iterations(&self) -> u64 {
        self.iters
    }

    /// Updates in which every weight was zero or non-finite. The original raises `ValueError` from
    /// `np.random.choice` on the next update and the node dies; this port restarts from uniform
    /// weights and counts the event.
    pub fn degenerate_updates(&self) -> u64 {
        self.degenerate_updates
    }

    pub fn inferred_pose(&self) -> Option<[f64; 3]> {
        self.inferred_pose
    }

    pub fn downsampled_angles(&self) -> &[f32] {
        &self.downsampled_angles
    }

    /// Static `base_link -> laser` transform `(dx, dy, dyaw)`, from the node's TF lookup. Until it
    /// is set, `/pf/pose/odom` reports the laser pose, as the unicorn node does while TF is down.
    /// The creating_autonomous_car node never converts, so simply do not call this for it.
    pub fn set_base_to_laser(&mut self, dx: f64, dy: f64, dyaw: f64) {
        self.bl2laser = Some((dx, dy, dyaw));
    }

    /// `_laser_pose_to_base_link`: `T_map_base = T_map_laser * inv(T_base_laser)`.
    pub fn laser_pose_to_base_link(pose: [f64; 3], bl2laser: (f64, f64, f64)) -> [f64; 3] {
        let (dx, dy, dyaw) = bl2laser;
        let (s, c) = dyaw.sin_cos();
        let ix = -(c * dx + s * dy);
        let iy = -(-s * dx + c * dy);
        let (sl, cl) = pose[2].sin_cos();
        [
            pose[0] + cl * ix - sl * iy,
            pose[1] + sl * ix + cl * iy,
            pose[2] - dyaw,
        ]
    }

    /// `initialize_global`: uniform over the permissible cells and all headings.
    pub fn initialize_global(&mut self) {
        let n = self.params.max_particles;
        for p in self.particles.iter_mut() {
            let (col, row) = self.permissible[self.rng.below(self.permissible.len())];
            p[0] = col as f64;
            p[1] = row as f64;
        }
        for p in self.particles.iter_mut() {
            p[2] = self.rng.uniform() * std::f64::consts::PI * 2.0;
        }
        map_to_world(&mut self.particles, &self.map_info);
        self.weights.fill(1.0 / n as f64);
    }

    /// `initialize_particles_pose` (`/initialpose`).
    pub fn initialize_pose(&mut self, x: f64, y: f64, yaw: f64) {
        let n = self.params.max_particles;
        self.weights.fill(1.0 / n as f64);
        for p in self.particles.iter_mut() {
            p[0] = x + 0.5 * self.rng.normal();
        }
        for p in self.particles.iter_mut() {
            p[1] = y + 0.5 * self.rng.normal();
        }
        for p in self.particles.iter_mut() {
            p[2] = yaw + 0.4 * self.rng.normal();
        }
    }

    /// `lidarCB`. Returns the update's outputs when this callback ran one.
    pub fn lidar_cb(&mut self, scan: &ScanInput<'_>) -> Result<Option<PfUpdate>, PfError> {
        let n = scan.ranges.len();
        if n == 0 {
            return Err(PfError::EmptyScan);
        }
        match self.full_beam_count {
            None => {
                self.full_beam_count = Some(n);
                self.downsampled_angles.clear();
                let step = if n > 1 {
                    (scan.angle_max - scan.angle_min) / (n - 1) as f64
                } else {
                    0.0
                };
                for i in (0..n).step_by(self.params.angle_step) {
                    // np.linspace forces the last sample to the stop value.
                    let a = if i == n - 1 && n > 1 {
                        scan.angle_max
                    } else {
                        scan.angle_min + i as f64 * step
                    };
                    self.downsampled_angles.push(a as f32);
                }
                self.angle_table = AngleTable::new(&self.downsampled_angles);
                self.base_angles = self.downsampled_angles.clone();
            }
            Some(expected) if expected != n => {
                return Err(PfError::ScanLength { got: n, expected })
            }
            Some(_) => {}
        }
        self.downsampled_ranges.clear();
        self.downsampled_ranges
            .extend(scan.ranges.iter().step_by(self.params.angle_step).copied());
        self.apply_nan_as_max();
        self.apply_skip_nan();
        self.lidar_initialized = true;

        if self.odom_model == OdomModel::PoseDelta {
            return Ok(None);
        }
        if let Some(last) = self.last_scan_time {
            let dt = scan.stamp - last;
            if dt > 0.0 {
                self.odometry_data = self.velocity_action(dt);
            }
        }
        self.last_scan_time = Some(scan.stamp);
        Ok(self.update())
    }

    /// `[vx * dt, 0, wz * dt]`. With `fix_pf_laser_velocity` and a known `base_link -> laser`
    /// transform, the velocity is that of the laser, whose pose this filter estimates:
    /// `v_laser = v_base + w x r`, expressed in the laser frame.
    fn velocity_action(&self, dt: f64) -> [f64; 3] {
        let (v, w) = (self.current_speed, self.current_angular);
        match self.bl2laser {
            Some((dx, dy, dyaw)) if self.params.fix_pf_laser_velocity => {
                let (vx, vy) = (v - w * dy, w * dx);
                let (s, c) = dyaw.sin_cos();
                [(c * vx + s * vy) * dt, (-s * vx + c * vy) * dt, w * dt]
            }
            _ => [v * dt, 0.0, w * dt],
        }
    }

    /// `fix_pf_nan_as_max`: infinity clamps to the sensor table's last row, the max-range row.
    fn apply_nan_as_max(&mut self) {
        if self.params.fix_pf_nan_as_max {
            for r in self.downsampled_ranges.iter_mut().filter(|r| r.is_nan()) {
                *r = f32::INFINITY;
            }
        }
    }

    /// `fix_pf_skip_nan`: this scan's sensor model uses only its non-NaN beams; the beam angles
    /// and the angle table follow the kept beams.
    fn apply_skip_nan(&mut self) {
        if !self.params.fix_pf_skip_nan || self.base_angles.len() != self.downsampled_ranges.len() {
            return;
        }
        self.downsampled_angles.clear();
        let mut k = 0;
        for i in 0..self.base_angles.len() {
            let r = self.downsampled_ranges[i];
            if !r.is_nan() {
                self.downsampled_angles.push(self.base_angles[i]);
                self.downsampled_ranges[k] = r;
                k += 1;
            }
        }
        self.downsampled_ranges.truncate(k);
        self.angle_table = AngleTable::new(&self.downsampled_angles);
    }

    /// `odomCB`. `pose` is `[x, y, yaw]` of the message and is only read by [`OdomModel::PoseDelta`].
    pub fn odom_cb(&mut self, pose: [f64; 3], vx: f64, yaw_rate: f64) -> Option<PfUpdate> {
        self.current_speed = vx;
        match self.odom_model {
            OdomModel::Velocity => {
                self.current_angular = yaw_rate;
                self.odom_initialized = true;
                None
            }
            OdomModel::PoseDelta => {
                if let Some(last) = self.last_pose {
                    let (s, c) = (-last[2]).sin_cos();
                    let dx = pose[0] - last[0];
                    let dy = pose[1] - last[1];
                    self.odometry_data = [c * dx - s * dy, s * dx + c * dy, pose[2] - last[2]];
                    self.odom_initialized = true;
                }
                self.last_pose = Some(pose);
                self.update()
            }
        }
    }

    /// `update`: one MCL step when the filter has everything it needs.
    pub fn update(&mut self) -> Option<PfUpdate> {
        if !(self.lidar_initialized && self.odom_initialized) {
            return None;
        }
        self.iters += 1;
        let action = self.odometry_data;
        self.odometry_data = [0.0; 3];
        self.mcl(action);
        let pose = self.expected_pose();
        self.inferred_pose = Some(pose);
        let odom = (self.params.publish_odom != 0).then(|| PfOdom {
            pose: match self.bl2laser {
                Some(t) => Self::laser_pose_to_base_link(pose, t),
                None => pose,
            },
            covariance: self.covariance(),
            pose_covariance: self.pose_covariance(),
            speed: self.current_speed,
        });
        Some(PfUpdate {
            inferred_pose: pose,
            odom,
            publish_tf: self.params.publish_tf,
        })
    }

    fn mcl(&mut self, action: [f64; 3]) {
        self.propose();
        self.motion_model(action);
        self.sensor_model();
        self.normalize();
        std::mem::swap(&mut self.particles, &mut self.proposal);
    }

    /// `np.random.choice(indices, N, p=weights)`: inverse-CDF sampling, one uniform per draw.
    fn propose(&mut self) {
        let mut sum = 0.0;
        for (c, w) in self.cdf.iter_mut().zip(&self.weights) {
            sum += *w;
            *c = sum;
        }
        for c in self.cdf.iter_mut() {
            *c /= sum;
        }
        let last = self.particles.len() - 1;
        for slot in self.proposal.iter_mut() {
            let u = self.rng.uniform();
            let i = self.cdf.partition_point(|&c| c <= u).min(last);
            *slot = self.particles[i];
        }
    }

    /// `motion_model`. Noise is drawn per axis in the same order as the three `np.random.normal` calls.
    fn motion_model(&mut self, action: [f64; 3]) {
        for p in self.proposal.iter_mut() {
            let (s, c) = p[2].sin_cos();
            p[0] += c * action[0] - s * action[1];
            p[1] += s * action[0] + c * action[1];
            p[2] += action[2];
        }
        let dx = self.params.motion_dispersion_x;
        let dy = self.params.motion_dispersion_y;
        let dt = self.params.motion_dispersion_theta;
        for p in self.proposal.iter_mut() {
            p[0] += dx * self.rng.normal();
        }
        for p in self.proposal.iter_mut() {
            p[1] += dy * self.rng.normal();
        }
        for p in self.proposal.iter_mut() {
            p[2] += dt * self.rng.normal();
        }
    }

    /// `sensor_model` for all variants. Weights are the particle's table product raised to `1/squash`.
    fn sensor_model(&mut self) {
        let num_rays = self.downsampled_angles.len();
        let n = self.proposal.len();
        if self.downsampled_ranges.len() != num_rays {
            return;
        }
        if num_rays == 0 {
            // Only reachable with `fix_pf_skip_nan` when every beam was left out: no
            // measurement, so all particles keep equal weight.
            self.weights.resize(n, 1.0);
            self.weights.fill(1.0);
            return;
        }
        let inv = self.inv_squash;
        let squash = move |w: f64| w.powf(inv);
        match self.variant {
            RangelibVariant::RepeatAnglesEvalSensor => {
                self.fill_queries();
                self.ranges.resize(num_rays * n, 0.0);
                match self.trig_mode {
                    TrigMode::Exact => self.range_method.calc_range_repeat_angles(
                        &self.queries,
                        &self.downsampled_angles,
                        &mut self.ranges,
                        &self.exec,
                    ),
                    TrigMode::Table => self.range_method.calc_range_repeat_angles_table(
                        &self.queries,
                        &self.angle_table,
                        &mut self.ranges,
                        &self.exec,
                    ),
                }
                self.range_method.eval_sensor_model(
                    &self.downsampled_ranges,
                    &self.ranges,
                    &mut self.weights,
                    squash,
                    &self.exec,
                    &mut self.obs_rows,
                );
            }
            RangelibVariant::RepeatAnglesEvalSensorOneShot => {
                self.fill_queries();
                self.range_method
                    .calc_range_repeat_angles_eval_sensor_model(
                        &self.queries,
                        &self.downsampled_angles,
                        &self.downsampled_ranges,
                        &mut self.weights,
                        squash,
                        &self.exec,
                        &mut self.obs_rows,
                    );
            }
            RangelibVariant::CalcRangeManyEvalSensor => {
                self.fill_many_queries();
                self.ranges.resize(num_rays * n, 0.0);
                self.range_method
                    .calc_range_many(&self.queries, &mut self.ranges, &self.exec);
                self.range_method.eval_sensor_model(
                    &self.downsampled_ranges,
                    &self.ranges,
                    &mut self.weights,
                    squash,
                    &self.exec,
                    &mut self.obs_rows,
                );
            }
            RangelibVariant::NoEvalSensorModel => {
                self.fill_many_queries();
                self.ranges.resize(num_rays * n, 0.0);
                self.range_method
                    .calc_range_many(&self.queries, &mut self.ranges, &self.exec);
                self.eval_python_sensor_model(num_rays);
            }
            // With 'rm' the original logs that radial optimizations need CDDT and leaves the
            // weights untouched, so the update has no measurement information. Kept as is.
            RangelibVariant::RadialCddtOptimizations => {}
        }
    }

    /// The Python table lookup of `VAR_NO_EVAL_SENSOR_MODEL`: rounds where the C++ truncates.
    fn eval_python_sensor_model(&mut self, num_rays: usize) {
        let res = self.map_info.resolution as f32;
        let max_px = self.max_range_px as f32;
        let width = self.max_range_px + 1;
        // obs[obs > MAX] = MAX leaves NaN and negatives. astype(uint16) turns NaN into 0 here, and
        // the original raises IndexError on values that round below zero; those clamp to 0.
        let index = |v: f32| -> usize {
            let c = v / res;
            let c = if c > max_px { max_px } else { c };
            rint(c).max(0.0) as usize
        };
        self.obs_px.clear();
        self.obs_px.extend(self.downsampled_ranges.iter().copied());
        for (w, chunk) in self
            .weights
            .iter_mut()
            .zip(self.ranges.chunks_exact(num_rays))
        {
            let mut weight = 1.0f64;
            for (&o, &d) in self.obs_px.iter().zip(chunk) {
                weight *= self.sensor_model_table[index(o) * width + index(d)];
            }
            *w = weight.powf(self.inv_squash);
        }
    }

    fn fill_queries(&mut self) {
        self.queries.clear();
        self.queries.extend(
            self.proposal
                .iter()
                .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]),
        );
    }

    fn fill_many_queries(&mut self) {
        self.queries.clear();
        for p in &self.proposal {
            let (x, y, th) = (p[0] as f32, p[1] as f32, p[2] as f32);
            self.queries
                .extend(self.downsampled_angles.iter().map(|&a| [x, y, th + a]));
        }
    }

    fn normalize(&mut self) {
        let sum: f64 = self.weights.iter().sum();
        if sum > 0.0 && sum.is_finite() {
            for w in self.weights.iter_mut() {
                *w /= sum;
            }
        } else {
            self.degenerate_updates += 1;
            self.weights.fill(1.0 / self.params.max_particles as f64);
        }
    }

    /// `expected_pose`: `np.dot(particles.T, weights)`. Plain average of the heading, not circular,
    /// unless `fix_pf_circular_mean`.
    fn expected_pose(&self) -> [f64; 3] {
        let mut out = [0.0; 3];
        for (p, w) in self.particles.iter().zip(&self.weights) {
            out[0] += p[0] * w;
            out[1] += p[1] * w;
            out[2] += p[2] * w;
        }
        if self.params.fix_pf_circular_mean {
            out[2] = self.circular_mean();
        }
        out
    }

    fn circular_mean(&self) -> f64 {
        let (mut s, mut c) = (0.0, 0.0);
        for (p, w) in self.particles.iter().zip(&self.weights) {
            let (sp, cp) = p[2].sin_cos();
            s += w * sp;
            c += w * cp;
        }
        s.atan2(c)
    }

    /// `np.cov(particles, rowvar=False, ddof=0, aweights=weights)`.
    fn covariance(&self) -> [f64; 9] {
        let mut wsum = 0.0;
        let mut avg = [0.0; 3];
        for (p, &w) in self.particles.iter().zip(&self.weights) {
            wsum += w;
            for k in 0..3 {
                avg[k] += p[k] * w;
            }
        }
        for a in &mut avg {
            *a /= wsum;
        }
        // The heading spread has to be taken about the same mean that is reported.
        let circular = self
            .params
            .fix_pf_circular_mean
            .then(|| self.circular_mean());
        let mut c = [0.0; 9];
        for (p, &w) in self.particles.iter().zip(&self.weights) {
            let dyaw = match circular {
                Some(mean) => (p[2] - mean).sin().atan2((p[2] - mean).cos()),
                None => p[2] - avg[2],
            };
            let d = [p[0] - avg[0], p[1] - avg[1], dyaw];
            for i in 0..3 {
                for j in 0..3 {
                    c[i * 3 + j] += w * d[i] * d[j];
                }
            }
        }
        for v in &mut c {
            *v /= wsum;
        }
        c
    }

    /// `pose.covariance` of `/pf/pose/odom`, for the current particles.
    pub fn pose_covariance(&self) -> [f64; 36] {
        let c = self.covariance();
        let mut out = [0.0; 36];
        if self.params.fix_pf_covariance {
            const SLOT: [usize; 3] = [0, 1, 5];
            for i in 0..3 {
                for j in 0..3 {
                    out[SLOT[i] * 6 + SLOT[j]] = c[i * 3 + j];
                }
            }
        } else {
            out[..9].copy_from_slice(&c);
        }
        out
    }

    /// Ranges for `/pf/viz/fake_scan` from the inferred pose.
    pub fn fake_scan(&self) -> Option<Vec<f32>> {
        let pose = self.inferred_pose?;
        let queries: Vec<[f32; 3]> = self
            .downsampled_angles
            .iter()
            .map(|&a| [pose[0] as f32, pose[1] as f32, a + pose[2] as f32])
            .collect();
        let mut out = vec![0.0; queries.len()];
        self.range_method
            .calc_range_many(&queries, &mut out, &Exec::Serial);
        Some(out)
    }

    /// Particles for `/pf/viz/particles`: all of them, or `max_viz_particles` drawn by weight.
    pub fn viz_particles(&mut self) -> Vec<[f64; 3]> {
        if self.params.max_particles <= self.params.max_viz_particles {
            return self.particles.clone();
        }
        let mut sum = 0.0;
        for (c, w) in self.cdf.iter_mut().zip(&self.weights) {
            sum += *w;
            *c = sum;
        }
        let last = self.particles.len() - 1;
        (0..self.params.max_viz_particles)
            .map(|_| {
                let u = self.rng.uniform() * sum;
                self.particles[self.cdf.partition_point(|&c| c <= u).min(last)]
            })
            .collect()
    }

    /// Runs just the sensor model on given particles and observation, for tests and benchmarks.
    /// `ranges` is the raw decimated observation.
    pub fn sensor_model_on(
        &mut self,
        particles: &[[f64; 3]],
        angles: &[f32],
        ranges: &[f32],
    ) -> Vec<f64> {
        self.proposal.clear();
        self.proposal.extend_from_slice(particles);
        self.downsampled_angles = angles.to_vec();
        self.base_angles = angles.to_vec();
        self.angle_table = AngleTable::new(angles);
        self.downsampled_ranges = ranges.to_vec();
        self.apply_nan_as_max();
        self.apply_skip_nan();
        self.weights.resize(particles.len(), 0.0);
        self.sensor_model();
        self.weights.clone()
    }

    /// Runs just the motion model on `particles`, for tests.
    pub fn motion_model_on(&mut self, particles: &[[f64; 3]], action: [f64; 3]) -> Vec<[f64; 3]> {
        self.proposal.clear();
        self.proposal.extend_from_slice(particles);
        self.motion_model(action);
        self.proposal.clone()
    }

    /// `expected_pose` and the covariance of the current particles, for tests.
    pub fn expected_for_test(&self) -> ([f64; 3], [f64; 9]) {
        (self.expected_pose(), self.covariance())
    }

    pub fn map_info(&self) -> &MapInfo {
        &self.map_info
    }
}

/// `np.rint`: round half to even.
fn rint(x: f32) -> f32 {
    let r = x.round();
    if (x - x.trunc()).abs() == 0.5 && r % 2.0 != 0.0 {
        r - x.signum()
    } else {
        r
    }
}
