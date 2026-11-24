//! Obstacle detection (`perception/src/detect.cpp`): adaptive-breakpoint clustering of the scan
//! points that lie on the track, then an L-shape fit per cluster.
//!
//! The ROS node's callbacks become [`Detect::laser_cb`], [`Detect::path_cb`] and
//! [`Detect::dyn_param_cb`]; its timer body becomes [`Detect::timer_callback`]. The `map -> laser`
//! transform that the node looks up through tf2 is an argument, and `None` means the lookup failed.

use crate::frenet_cpp::CppFrenetConverter;
use crate::grid_filter::GridFilter;
use crate::PerceptionError;
use serde_yaml::{Mapping, Value};
use std::f64::consts::PI;
use std::path::Path;
use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_core::Wpnt;

pub type Point2D = (f64, f64);

const NUM_CANDIDATES: usize = 90;

/// Parameters of the `detect` node. `Default` holds the values `detect.cpp` declares;
/// [`DetectParams::from_yaml`] applies `opponent_tracker_params.yaml` over them.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectParams {
    pub rate_detect: f64,
    pub min_size_n: i32,
    pub min_size_m: f64,
    pub max_size_m: f64,
    pub lambda_deg: f64,
    pub sigma: f64,
    pub min_2_points_dist: f64,
    pub new_cluster_threshold_m: f64,
    /// Declared and saved, but no code in `detect.cpp` reads it.
    pub max_viewing_distance: f64,
    /// Only feeds arrays in `pathCb` that nothing reads, so it has no effect on detection.
    pub boundaries_inflation: f64,
    pub filter_kernel_size: i32,
    pub measure: bool,
    pub from_bag: bool,
    pub save_params: bool,
}

impl Default for DetectParams {
    fn default() -> Self {
        Self {
            rate_detect: 10.0,
            min_size_n: 10,
            min_size_m: 0.2,
            max_size_m: 0.5,
            lambda_deg: 0.0,
            sigma: 0.0,
            min_2_points_dist: 0.01,
            new_cluster_threshold_m: 0.4,
            max_viewing_distance: 9.0,
            boundaries_inflation: 0.1,
            filter_kernel_size: 1,
            measure: false,
            from_bag: false,
            save_params: false,
        }
    }
}

fn number(block: &Value, name: &str, default: f64) -> Result<f64, PerceptionError> {
    match block.get(name) {
        None => Ok(default),
        Some(v) => v.as_f64().ok_or_else(|| PerceptionError::Param {
            name: name.into(),
            problem: format!("expected a number, got {v:?}"),
        }),
    }
}

fn boolean(block: &Value, name: &str, default: bool) -> Result<bool, PerceptionError> {
    match block.get(name) {
        None => Ok(default),
        Some(v) => v.as_bool().ok_or_else(|| PerceptionError::Param {
            name: name.into(),
            problem: format!("expected a bool, got {v:?}"),
        }),
    }
}

impl DetectParams {
    /// Reads the `detect: ros__parameters:` block. Numbers may be int or float, like
    /// `declareNumber`; `min_size_n` and `filter_kernel_size` truncate like `static_cast<int>`.
    pub fn from_yaml(path: impl AsRef<Path>) -> Result<Self, PerceptionError> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|source| PerceptionError::Io {
            path: path.display().to_string(),
            source,
        })?;
        let root: Value = serde_yaml::from_str(&text).map_err(|source| PerceptionError::Yaml {
            path: path.display().to_string(),
            source,
        })?;
        let block = root
            .get("detect")
            .and_then(|d| d.get("ros__parameters"))
            .unwrap_or(&Value::Null);
        Self::from_block(block)
    }

    /// Reads the contents of a `ros__parameters` block, such as a node's parameter overrides.
    pub fn from_block(block: &Value) -> Result<Self, PerceptionError> {
        let d = Self::default();
        Ok(Self {
            rate_detect: number(block, "rate_detect", d.rate_detect)?,
            min_size_n: number(block, "min_size_n", d.min_size_n as f64)? as i32,
            min_size_m: number(block, "min_size_m", d.min_size_m)?,
            max_size_m: number(block, "max_size_m", d.max_size_m)?,
            lambda_deg: number(block, "lambda_deg", d.lambda_deg)?,
            sigma: number(block, "sigma", d.sigma)?,
            min_2_points_dist: number(block, "min_2_points_dist", d.min_2_points_dist)?,
            new_cluster_threshold_m: number(
                block,
                "new_cluster_threshold_m",
                d.new_cluster_threshold_m,
            )?,
            max_viewing_distance: number(block, "max_viewing_distance", d.max_viewing_distance)?,
            boundaries_inflation: number(block, "boundaries_inflation", d.boundaries_inflation)?,
            filter_kernel_size: number(block, "filter_kernel_size", d.filter_kernel_size as f64)?
                as i32,
            measure: boolean(block, "measure", d.measure)?,
            from_bag: boolean(block, "from_bag", d.from_bag)?,
            save_params: boolean(block, "save_params", d.save_params)?,
        })
    }
}

/// `geometry_msgs/TransformStamped`: `rotation` is `[x, y, z, w]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
}

impl Transform {
    /// `tf2::Matrix3x3::setRotation`: rows of the rotation matrix. A zero quaternion gives NaN
    /// entries, as in tf2, and the grid filter then rejects every point.
    fn basis(&self) -> [[f64; 3]; 3] {
        let [x, y, z, w] = self.rotation;
        let s = 2.0 / (x * x + y * y + z * z + w * w);
        let (xs, ys, zs) = (x * s, y * s, z * s);
        let (wx, wy, wz) = (w * xs, w * ys, w * zs);
        let (xx, xy, xz) = (x * xs, x * ys, x * zs);
        let (yy, yz, zz) = (y * ys, y * zs, z * zs);
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ]
    }
}

/// `class Obstacle` in `detect.h`: an L-shape fit in map coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LShapeObstacle {
    pub id: i32,
    pub center_x: f64,
    pub center_y: f64,
    pub size: f64,
    pub theta: f64,
}

impl LShapeObstacle {
    /// `Obstacle::squaredDist`.
    pub fn squared_dist(&self, other: &Self) -> f64 {
        let (dx, dy) = (
            self.center_x - other.center_x,
            self.center_y - other.center_y,
        );
        dx * dx + dy * dy
    }
}

/// What one timer tick publishes, in terms of the original's topics.
#[derive(Debug, Clone, Default)]
pub struct DetectOutput {
    /// `/detect/raw_obstacles`.
    pub raw_obstacles: Vec<Obstacle>,
    /// `/detect/on_track_points`; filled only when `measure` is set.
    pub on_track_points: Vec<Point2D>,
}

/// Cached `cos`/`sin` per beam. The original recomputes them for every beam on every tick.
#[derive(Debug, Clone, Default)]
struct BeamTable {
    key: (f64, f64, usize),
    cos_sin: Vec<(f64, f64)>,
}

impl BeamTable {
    fn prepare(&mut self, angle_min: f64, d_phi: f64, n: usize) {
        if self.key != (angle_min, d_phi, n) || self.cos_sin.len() != n {
            self.key = (angle_min, d_phi, n);
            self.cos_sin.clear();
            self.cos_sin.extend((0..n).map(|i| {
                let angle = angle_min + i as f64 * d_phi;
                (angle.cos(), angle.sin())
            }));
        }
    }
}

pub struct Detect {
    pub params: DetectParams,
    lambda_angle: f64,
    grid: GridFilter,
    frenet: Option<CppFrenetConverter>,
    track_length: f64,
    scan: Option<LaserScan>,
    /// `T_`. Keeps its last value when a transform lookup fails, as the member does in C++.
    translation: [f64; 3],
    beams: BeamTable,
    /// Clusters of this tick, then a pool of emptied ones, so a tick does not allocate.
    clusters: Vec<Vec<Point2D>>,
    pool: Vec<Vec<Point2D>>,
    candidates: Vec<(f64, f64, f64)>,
    proj1: Vec<f64>,
    proj2: Vec<f64>,
    fits: Vec<LShapeObstacle>,
    tracked_obstacles: Vec<LShapeObstacle>,
    output: DetectOutput,
}

impl Detect {
    /// `Detect::Detect`, given a loaded map. Applies `filter_kernel_size` to the grid.
    pub fn new(params: DetectParams, mut grid: GridFilter) -> Self {
        grid.set_erosion_kernel_size(params.filter_kernel_size);
        let lambda_angle = params.lambda_deg * PI / 180.0;
        let end_angle = PI / 2.0 - PI / 180.0;
        let step = end_angle / (NUM_CANDIDATES - 1) as f64;
        let candidates = (0..NUM_CANDIDATES)
            .map(|j| {
                let a = j as f64 * step;
                (a, a.cos(), a.sin())
            })
            .collect();
        Self {
            params,
            lambda_angle,
            grid,
            frenet: None,
            track_length: 0.0,
            scan: None,
            translation: [0.0; 3],
            beams: BeamTable::default(),
            clusters: Vec::new(),
            pool: Vec::new(),
            candidates,
            proj1: Vec::new(),
            proj2: Vec::new(),
            fits: Vec::new(),
            tracked_obstacles: Vec::new(),
            output: DetectOutput::default(),
        }
    }

    /// `laserCb`.
    pub fn laser_cb(&mut self, scan: LaserScan) {
        self.scan = Some(scan);
    }

    /// `pathCb` on `/global_waypoints_scaled`. A path too short for the closed-contour converter
    /// is rejected and the previous path stays; the original would abort.
    pub fn path_cb(&mut self, wpnts: &[Wpnt]) -> Result<(), PerceptionError> {
        self.frenet = Some(CppFrenetConverter::new(wpnts, true)?);
        self.track_length = wpnts[wpnts.len() - 1].s_m;
        Ok(())
    }

    /// `dynParamCb` for numeric parameters. Returns `false` for names the callback ignores.
    /// As in the original, `rate_detect` and `min_2_points_dist` cannot be changed at runtime.
    pub fn dyn_param_cb(&mut self, name: &str, value: f64) -> bool {
        match name {
            "min_size_n" => self.params.min_size_n = value as i32,
            "min_size_m" => self.params.min_size_m = value,
            "max_size_m" => self.params.max_size_m = value,
            "max_viewing_distance" => self.params.max_viewing_distance = value,
            "boundaries_inflation" => self.params.boundaries_inflation = value,
            "filter_kernel_size" => {
                self.params.filter_kernel_size = value as i32;
                self.grid.set_erosion_kernel_size(value as i32);
            }
            "new_cluster_threshold_m" => self.params.new_cluster_threshold_m = value,
            "lambda_deg" => {
                self.params.lambda_deg = value;
                self.lambda_angle = value * PI / 180.0;
            }
            "sigma" => self.params.sigma = value,
            _ => return false,
        }
        true
    }

    /// The guard at the top of `timerCallback`: a scan and a path have arrived.
    pub fn ready(&self) -> bool {
        self.scan.is_some() && self.frenet.is_some()
    }

    /// `timerCallback`. `None` until a scan and a path have arrived (nothing is published then).
    pub fn timer_callback(&mut self, transform: Option<&Transform>) -> Option<&DetectOutput> {
        let scan = self.scan.take()?;
        if self.frenet.is_none() {
            self.scan = Some(scan);
            return None;
        }
        self.clustering(&scan, transform);
        self.scan = Some(scan);
        self.fitting_l_shape();
        self.check_obstacles();
        self.publish_obstacles_message();
        Some(&self.output)
    }

    /// `clustering`: fills [`Detect::clusters`].
    pub fn clustering(&mut self, scan: &LaserScan, transform: Option<&Transform>) {
        self.pool.append(&mut self.clusters);
        for c in &mut self.pool {
            c.clear();
        }
        self.output.on_track_points.clear();
        let Some(transform) = transform else {
            return; // tf lookup failed: the original logs and returns an empty list.
        };
        self.translation = transform.translation;
        let [tx, ty, tz] = transform.translation;
        let m = transform.basis();

        let n = scan.ranges.len();
        let d_phi = scan.angle_increment;
        self.beams.prepare(scan.angle_min, d_phi, n);
        let div_const = d_phi.sin() / (self.lambda_angle - d_phi).sin();
        let sigma = self.params.sigma;
        let threshold = self.params.new_cluster_threshold_m;
        let z_lf = -tz;

        for (&r, &(cos, sin)) in scan.ranges.iter().zip(&self.beams.cos_sin) {
            let (x_lf, y_lf) = (r * cos, r * sin);
            let curr = (
                m[0][0] * x_lf + m[0][1] * y_lf + m[0][2] * z_lf + tx,
                m[1][0] * x_lf + m[1][1] * y_lf + m[1][2] * z_lf + ty,
            );
            if !self.grid.is_point_inside(curr.0, curr.1) {
                continue;
            }
            if self.params.measure {
                self.output.on_track_points.push(curr);
            }
            let d_max = r * div_const + 3.0 * sigma;
            let joins_last = self
                .clusters
                .last()
                .and_then(|c| c.last())
                .map(|&last| euclidean_distance(curr, last) < d_max);
            match joins_last {
                None => Self::new_cluster(&mut self.clusters, &mut self.pool, curr),
                Some(true) => {
                    if let Some(c) = self.clusters.last_mut() {
                        c.push(curr);
                    }
                }
                Some(false) => {
                    let mut min_distance = f64::MAX;
                    let mut min_index = 0;
                    for (j, c) in self.clusters.iter().enumerate() {
                        if let Some(&last) = c.last() {
                            let distance = euclidean_distance(curr, last);
                            if distance < min_distance {
                                min_distance = distance;
                                min_index = j;
                            }
                        }
                    }
                    if min_distance < threshold {
                        // Move the nearest cluster to the end, then extend it.
                        self.clusters[min_index..].rotate_left(1);
                        if let Some(c) = self.clusters.last_mut() {
                            c.push(curr);
                        }
                    } else {
                        Self::new_cluster(&mut self.clusters, &mut self.pool, curr);
                    }
                }
            }
        }

        // `cluster.size() < static_cast<size_t>(min_size_n_)`: a negative value becomes huge.
        let min_size = self.params.min_size_n as isize as usize;
        let mut i = 0;
        while i < self.clusters.len() {
            if self.clusters[i].len() < min_size {
                let mut c = self.clusters.remove(i);
                c.clear();
                self.pool.push(c);
            } else {
                i += 1;
            }
        }
    }

    fn new_cluster(clusters: &mut Vec<Vec<Point2D>>, pool: &mut Vec<Vec<Point2D>>, p: Point2D) {
        let mut c = pool.pop().unwrap_or_default();
        c.push(p);
        clusters.push(c);
    }

    /// `fittingLShape`: fills the fits from the current clusters.
    pub fn fitting_l_shape(&mut self) {
        self.fits.clear();
        let min_dist = self.params.min_2_points_dist;
        let min_size_m = self.params.min_size_m;
        for cluster in &self.clusters {
            if cluster.is_empty() {
                continue;
            }
            let (proj1, proj2) = (&mut self.proj1, &mut self.proj2);
            let mut best_score = f64::NEG_INFINITY;
            let mut best_index = 0;
            for (j, &(_, cos, sin)) in self.candidates.iter().enumerate() {
                proj1.clear();
                proj2.clear();
                let (mut max1, mut min1) = (f64::NEG_INFINITY, f64::INFINITY);
                let (mut max2, mut min2) = (f64::NEG_INFINITY, f64::INFINITY);
                for &(x, y) in cluster {
                    let p1 = x * cos + y * sin;
                    let p2 = -x * sin + y * cos;
                    proj1.push(p1);
                    proj2.push(p2);
                    if p1 > max1 {
                        max1 = p1;
                    }
                    if p1 < min1 {
                        min1 = p1;
                    }
                    if p2 > max2 {
                        max2 = p2;
                    }
                    if p2 < min2 {
                        min2 = p2;
                    }
                }
                let (mut n10, mut n11, mut n20, mut n21) = (0.0, 0.0, 0.0, 0.0);
                for (&p1, &p2) in proj1.iter().zip(proj2.iter()) {
                    let (d10, d11) = (-p1 + max1, p1 - min1);
                    let (d20, d21) = (-p2 + max2, p2 - min2);
                    n10 += d10 * d10;
                    n11 += d11 * d11;
                    n20 += d20 * d20;
                    n21 += d21 * d21;
                }
                let use_11 = f64::sqrt(n10) > f64::sqrt(n11);
                let use_21 = f64::sqrt(n20) > f64::sqrt(n21);
                let mut score = 0.0;
                for (&p1, &p2) in proj1.iter().zip(proj2.iter()) {
                    let d1 = if use_11 { p1 - min1 } else { -p1 + max1 };
                    let d2 = if use_21 { p2 - min2 } else { -p2 + max2 };
                    let mut d_val = if d2 < d1 { d2 } else { d1 };
                    if d_val < min_dist {
                        d_val = min_dist;
                    }
                    score += 1.0 / d_val;
                }
                // `std::max_element` keeps the first of equal maxima.
                if j == 0 || score > best_score {
                    best_score = score;
                    best_index = j;
                }
            }

            let (theta_opt, cos_opt, sin_opt) = self.candidates[best_index];
            let (mut max_d1, mut min_d1) = (f64::NEG_INFINITY, f64::INFINITY);
            let (mut max_d2, mut min_d2) = (f64::NEG_INFINITY, f64::INFINITY);
            for &(x, y) in cluster {
                let d1 = x * cos_opt + y * sin_opt;
                let d2 = -x * sin_opt + y * cos_opt;
                if d1 > max_d1 {
                    max_d1 = d1;
                }
                if d1 < min_d1 {
                    min_d1 = d1;
                }
                if d2 > max_d2 {
                    max_d2 = d2;
                }
                if d2 < min_d2 {
                    min_d2 = d2;
                }
            }

            let [tx, ty, _] = self.translation;
            let my_pos = (tx * cos_opt + ty * sin_opt, -tx * sin_opt + ty * cos_opt);
            let corners = [
                (max_d1, max_d2),
                (max_d1, min_d2),
                (min_d1, max_d2),
                (min_d1, min_d2),
            ];
            let mut closest = 0;
            let mut min_corner = f64::MAX;
            for (k, c) in corners.iter().enumerate() {
                let d = euclidean_distance(*c, my_pos);
                if d < min_corner {
                    min_corner = d;
                    closest = k;
                }
            }

            let (width, height) = (max_d1 - min_d1, max_d2 - min_d2);
            let mut rect_size = if height > width { height } else { width };
            if min_size_m > rect_size {
                rect_size = min_size_m;
            }

            let half = rect_size / 2.0;
            let (cx, cy) = corners[closest];
            let center = match closest {
                0 => (cx - half, cy - half),
                1 => (cx - half, cy + half),
                2 => (cx + half, cy - half),
                _ => (cx + half, cy + half),
            };
            self.fits.push(LShapeObstacle {
                id: 0,
                center_x: cos_opt * center.0 - sin_opt * center.1,
                center_y: sin_opt * center.0 + cos_opt * center.1,
                size: rect_size,
                theta: theta_opt,
            });
        }
    }

    /// `checkObstacles`: drops fits larger than `max_size_m` and numbers the rest.
    pub fn check_obstacles(&mut self) {
        self.tracked_obstacles.clear();
        let mut id = 0;
        for fit in &self.fits {
            if fit.size <= self.params.max_size_m {
                self.tracked_obstacles.push(LShapeObstacle { id, ..*fit });
                id += 1;
            }
        }
    }

    /// `publishObstaclesMessage`: fills `output.raw_obstacles`. Without a path there is nothing to
    /// convert against, so the list stays empty; `timer_callback` never gets here in that case.
    pub fn publish_obstacles_message(&mut self) {
        self.output.raw_obstacles.clear();
        let Some(frenet) = self.frenet.as_mut() else {
            return;
        };
        let l = self.track_length;
        for t in &self.tracked_obstacles {
            let mut idx = 0;
            let (s, d) = frenet.get_frenet_point(t.center_x, t.center_y, &mut idx, true);
            let half = t.size / 2.0;
            self.output.raw_obstacles.push(Obstacle {
                id: t.id,
                s_start: ((s - half) % l + l) % l,
                s_end: ((s + half) % l + l) % l,
                d_left: d + half,
                d_right: d - half,
                s_center: s,
                d_center: d,
                size: t.size,
                ..Default::default()
            });
        }
    }

    pub fn clusters(&self) -> &[Vec<Point2D>] {
        &self.clusters
    }

    pub fn fits(&self) -> &[LShapeObstacle] {
        &self.fits
    }

    pub fn tracked_obstacles(&self) -> &[LShapeObstacle] {
        &self.tracked_obstacles
    }

    pub fn output(&self) -> &DetectOutput {
        &self.output
    }

    pub fn grid(&self) -> &GridFilter {
        &self.grid
    }

    /// `saveYaml`: replaces only the `detect:` block of the shared params file.
    pub fn save_yaml(&self, path: impl AsRef<Path>) -> Result<(), PerceptionError> {
        let path = path.as_ref();
        let p = &self.params;
        let mut root = read_yaml_or_empty(path)?;
        let mut block = Mapping::new();
        let mut put = |k: &str, v: Value| {
            block.insert(Value::from(k), v);
        };
        put("rate_detect", Value::from(p.rate_detect));
        put("min_size_n", Value::from(p.min_size_n));
        put("min_size_m", Value::from(p.min_size_m));
        put("max_size_m", Value::from(p.max_size_m));
        put("lambda_deg", Value::from(self.lambda_angle * 180.0 / PI));
        put("sigma", Value::from(p.sigma));
        put("min_2_points_dist", Value::from(p.min_2_points_dist));
        put(
            "new_cluster_threshold_m",
            Value::from(p.new_cluster_threshold_m),
        );
        put("max_viewing_distance", Value::from(p.max_viewing_distance));
        put("boundaries_inflation", Value::from(p.boundaries_inflation));
        put("filter_kernel_size", Value::from(p.filter_kernel_size));
        put("measure", Value::from(p.measure));
        put("from_bag", Value::from(p.from_bag));
        put("save_params", Value::from(false));
        write_block(path, &mut root, "detect", block)
    }
}

#[inline]
fn euclidean_distance(a: Point2D, b: Point2D) -> f64 {
    let (dx, dy) = (a.0 - b.0, a.1 - b.1);
    (dx * dx + dy * dy).sqrt()
}

/// Loads a params file, treating a missing file as empty, as both `save_yaml`s do.
pub(crate) fn read_yaml_or_empty(path: &Path) -> Result<Mapping, PerceptionError> {
    match std::fs::read_to_string(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Mapping::new()),
        Err(source) => Err(PerceptionError::Io {
            path: path.display().to_string(),
            source,
        }),
        Ok(text) => match serde_yaml::from_str::<Value>(&text) {
            Ok(Value::Mapping(m)) => Ok(m),
            Ok(_) => Ok(Mapping::new()),
            Err(source) => Err(PerceptionError::Yaml {
                path: path.display().to_string(),
                source,
            }),
        },
    }
}

/// Sets `root[node].ros__parameters = block` and writes the file.
pub(crate) fn write_block(
    path: &Path,
    root: &mut Mapping,
    node: &str,
    block: Mapping,
) -> Result<(), PerceptionError> {
    let mut wrapper = Mapping::new();
    wrapper.insert(Value::from("ros__parameters"), Value::Mapping(block));
    root.insert(Value::from(node), Value::Mapping(wrapper));
    let text = serde_yaml::to_string(root).map_err(|source| PerceptionError::Yaml {
        path: path.display().to_string(),
        source,
    })?;
    std::fs::write(path, text).map_err(|source| PerceptionError::Io {
        path: path.display().to_string(),
        source,
    })
}
