//! Opponent tracking (`perception/scripts/multi_tracking.py`).
//!
//! Each measurement is associated with a track by position. Tracks vote on being static or moving
//! from the spread of their recent measurements, and moving ones get a Kalman filter over
//! `[s, v_s, d, v_d]`. The filter is filterpy's `ExtendedKalmanFilter` with `H = I`, inlined here.
//!
//! `StaticDynamic`'s callbacks keep their meaning; [`StaticDynamic::timer_callback`] is the timer
//! body. Class attributes of the original (`Opponent_state.rate`, `ObstacleSD.ttl`, ...) live in
//! [`TrackerParams`].

// Index loops read most naturally for the fixed-size matrix code here.
#![allow(clippy::needless_range_loop)]

use crate::detect::{read_yaml_or_empty, write_block};
use crate::PerceptionError;
use serde_yaml::{Mapping, Value};
use std::path::Path;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::Obstacle;
use unicorn_core::{FrenetConverter, Wpnt};

type Mat4 = [[f64; 4]; 4];
type Vec4 = [f64; 4];

const IDENTITY: Mat4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

#[inline]
fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] =
                a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    out
}

#[inline]
fn mul_vec(a: &Mat4, v: &Vec4) -> Vec4 {
    let mut out = [0.0; 4];
    for i in 0..4 {
        out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] + a[i][3] * v[3];
    }
    out
}

#[inline]
fn transpose(a: &Mat4) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[j][i] = a[i][j];
        }
    }
    out
}

#[inline]
fn add(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = *a;
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] += b[i][j];
        }
    }
    out
}

/// `numpy.linalg.inv` by Gauss-Jordan with partial pivoting. `None` when singular, where numpy
/// raises `LinAlgError`.
fn invert(a: &Mat4) -> Option<Mat4> {
    let mut m = *a;
    let mut inv = IDENTITY;
    for col in 0..4 {
        let mut pivot = col;
        for row in col + 1..4 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col] == 0.0 || m[pivot][col].is_nan() {
            return None;
        }
        m.swap(col, pivot);
        inv.swap(col, pivot);
        let p = m[col][col];
        for j in 0..4 {
            m[col][j] /= p;
            inv[col][j] /= p;
        }
        for row in 0..4 {
            if row != col {
                let f = m[row][col];
                for j in 0..4 {
                    m[row][j] -= f * m[col][j];
                    inv[row][j] -= f * inv[col][j];
                }
            }
        }
    }
    Some(inv)
}

/// `normalize_s`: wraps into `(-track_length / 2, track_length / 2]`.
#[inline]
pub fn normalize_s(s: f64, track_length: f64) -> f64 {
    let s = py_mod(s, track_length);
    if s > track_length / 2.0 {
        s - track_length
    } else {
        s
    }
}

/// Parameters of the `tracking` node, by their yaml names. All are required except `measure`,
/// `from_bag` and `save_params`; a missing one makes the original fail on first use.
#[allow(non_snake_case)]
#[derive(Debug, Clone, PartialEq)]
pub struct TrackerParams {
    pub rate_tracking: f64,
    pub P_vs: f64,
    pub P_d: f64,
    pub P_vd: f64,
    pub measurment_var_s: f64,
    pub measurment_var_d: f64,
    pub measurment_var_vs: f64,
    pub measurment_var_vd: f64,
    pub process_var_vs: f64,
    pub process_var_vd: f64,
    pub max_dist: f64,
    pub var_pub: f64,
    pub aggro_multi: f64,
    pub dist_deletion: f64,
    pub dist_infront: f64,
    pub max_std: f64,
    pub min_std: f64,
    pub min_nb_meas: i64,
    pub noMemoryMode: bool,
    pub debug_mode: bool,
    pub publish_static: bool,
    pub ratio_to_glob_path: f64,
    pub ttl_dynamic: i64,
    pub ttl_static: i64,
    pub vs_reset: f64,
    pub measure: bool,
    pub from_bag: bool,
    /// T3, `multi_tracking.py:755`: a moving track's ttl restarts from `ttl_dynamic` on each match,
    /// instead of `ttl_static`, so it survives a short occlusion and keeps its id. It also coasts
    /// for that long after the obstacle is really gone. Default false.
    pub fix_ttl_dynamic: bool,
    /// T4, `multi_tracking.py:888-921`: a moving track over `var_pub` reports its last measurement
    /// on `/tracking/raw_obstacles`, instead of the message default s = 0, d = 0. Default false.
    pub fix_invalid_position: bool,
    /// T5, `multi_tracking.py:876`: a moving track that is not published as an estimate has
    /// `is_static = false`, instead of the default true. Default false.
    pub fix_static_flag: bool,
}

fn req<'a>(block: &'a Value, name: &str) -> Result<&'a Value, PerceptionError> {
    block.get(name).ok_or_else(|| PerceptionError::Param {
        name: name.into(),
        problem: "missing".into(),
    })
}

fn req_f64(block: &Value, name: &str) -> Result<f64, PerceptionError> {
    req(block, name)?
        .as_f64()
        .ok_or_else(|| PerceptionError::Param {
            name: name.into(),
            problem: "expected a number".into(),
        })
}

fn req_int(block: &Value, name: &str) -> Result<i64, PerceptionError> {
    req(block, name)?
        .as_i64()
        .ok_or_else(|| PerceptionError::Param {
            name: name.into(),
            problem: "expected an integer".into(),
        })
}

fn req_bool(block: &Value, name: &str) -> Result<bool, PerceptionError> {
    req(block, name)?
        .as_bool()
        .ok_or_else(|| PerceptionError::Param {
            name: name.into(),
            problem: "expected a bool".into(),
        })
}

impl TrackerParams {
    /// Reads the `tracking: ros__parameters:` block of `opponent_tracker_params.yaml`.
    pub fn from_yaml(path: impl AsRef<Path>) -> Result<Self, PerceptionError> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|source| PerceptionError::Io {
            path: path.display().to_string(),
            source,
        })?;
        Self::from_yaml_str(&text).map_err(|e| match e {
            PerceptionError::Yaml { source, .. } => PerceptionError::Yaml {
                path: path.display().to_string(),
                source,
            },
            other => other,
        })
    }

    pub fn from_yaml_str(text: &str) -> Result<Self, PerceptionError> {
        let root: Value = serde_yaml::from_str(text).map_err(|source| PerceptionError::Yaml {
            path: "<string>".into(),
            source,
        })?;
        Self::from_block(
            root.get("tracking")
                .and_then(|d| d.get("ros__parameters"))
                .unwrap_or(&Value::Null),
        )
    }

    /// Reads the contents of a `ros__parameters` block, such as a node's parameter overrides.
    pub fn from_block(b: &Value) -> Result<Self, PerceptionError> {
        let rate_tracking = req_f64(b, "rate_tracking")?;
        if rate_tracking.is_nan() || rate_tracking <= 0.0 {
            return Err(PerceptionError::Param {
                name: "rate_tracking".into(),
                problem: "must be positive".into(),
            });
        }
        Ok(Self {
            rate_tracking,
            P_vs: req_f64(b, "P_vs")?,
            P_d: req_f64(b, "P_d")?,
            P_vd: req_f64(b, "P_vd")?,
            measurment_var_s: req_f64(b, "measurment_var_s")?,
            measurment_var_d: req_f64(b, "measurment_var_d")?,
            measurment_var_vs: req_f64(b, "measurment_var_vs")?,
            measurment_var_vd: req_f64(b, "measurment_var_vd")?,
            process_var_vs: req_f64(b, "process_var_vs")?,
            process_var_vd: req_f64(b, "process_var_vd")?,
            max_dist: req_f64(b, "max_dist")?,
            var_pub: req_f64(b, "var_pub")?,
            aggro_multi: req_f64(b, "aggro_multi")?,
            dist_deletion: req_f64(b, "dist_deletion")?,
            dist_infront: req_f64(b, "dist_infront")?,
            max_std: req_f64(b, "max_std")?,
            min_std: req_f64(b, "min_std")?,
            min_nb_meas: req_int(b, "min_nb_meas")?,
            noMemoryMode: req_bool(b, "noMemoryMode")?,
            debug_mode: req_bool(b, "debug_mode")?,
            publish_static: req_bool(b, "publish_static")?,
            ratio_to_glob_path: req_f64(b, "ratio_to_glob_path")?,
            ttl_dynamic: req_int(b, "ttl_dynamic")?,
            ttl_static: req_int(b, "ttl_static")?,
            vs_reset: req_f64(b, "vs_reset")?,
            measure: b.get("measure").and_then(Value::as_bool).unwrap_or(false),
            from_bag: b.get("from_bag").and_then(Value::as_bool).unwrap_or(false),
            fix_ttl_dynamic: b
                .get("fix_ttl_dynamic")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            fix_invalid_position: b
                .get("fix_invalid_position")
                .and_then(Value::as_bool)
                .unwrap_or(false),
            fix_static_flag: b
                .get("fix_static_flag")
                .and_then(Value::as_bool)
                .unwrap_or(false),
        })
    }
}

/// Parameters `dyn_param_cb` re-reads at runtime. The rest (`max_dist`, `var_pub`, the variances,
/// the gains) keep their start-up values, as in the original.
#[allow(non_snake_case)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynParams {
    pub ttl_dynamic: i64,
    pub ratio_to_glob_path: f64,
    pub ttl_static: i64,
    pub min_nb_meas: i64,
    pub dist_deletion: f64,
    pub dist_infront: f64,
    pub min_std: f64,
    pub max_std: f64,
    pub vs_reset: f64,
    pub aggro_multi: f64,
    pub debug_mode: bool,
    pub publish_static: bool,
    pub noMemoryMode: bool,
}

/// Filter matrices shared by all tracks; `Opponent_state.__init__` builds the same ones each time.
#[derive(Debug, Clone, Copy)]
struct KfModel {
    f: Mat4,
    f_t: Mat4,
    q: Mat4,
    r: Mat4,
    p0: Mat4,
}

impl KfModel {
    fn new(p: &TrackerParams) -> Self {
        let dt = 1.0 / p.rate_tracking;
        let f = [
            [1.0, dt, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, dt],
            [0.0, 0.0, 0.0, 1.0],
        ];
        // filterpy's `Q_discrete_white_noise(dim=2, dt, var)` for each axis, stacked by block_diag.
        let (a, b, c) = (0.25 * dt.powi(4), 0.5 * dt.powi(3), dt * dt);
        let (v1, v2) = (p.process_var_vs, p.process_var_vd);
        let q = [
            [a * v1, b * v1, 0.0, 0.0],
            [b * v1, c * v1, 0.0, 0.0],
            [0.0, 0.0, a * v2, b * v2],
            [0.0, 0.0, b * v2, c * v2],
        ];
        let diag = |d: [f64; 4]| {
            let mut m = [[0.0; 4]; 4];
            for i in 0..4 {
                m[i][i] = d[i];
            }
            m
        };
        Self {
            f,
            f_t: transpose(&f),
            q,
            r: diag([
                p.measurment_var_s,
                p.measurment_var_vs,
                p.measurment_var_d,
                p.measurment_var_vd,
            ]),
            p0: diag([
                p.measurment_var_s,
                p.process_var_vs,
                p.measurment_var_d,
                p.process_var_vd,
            ]),
        }
    }
}

/// `Opponent_state`: Kalman filter over `[s, v_s, d, v_d]`.
#[derive(Debug, Clone)]
pub struct OpponentState {
    pub id: i32,
    pub size: f64,
    pub is_initialised: bool,
    pub vs_list: Vec<f64>,
    pub avg_vs: f64,
    pub use_target_vel: bool,
    pub ttl: i64,
    pub x: Vec4,
    pub p: Mat4,
    pub vs_filt: [f64; 5],
    pub vd_filt: [f64; 5],
}

impl OpponentState {
    fn new(model: &KfModel) -> Self {
        Self {
            id: 0,
            size: 0.0,
            is_initialised: false,
            vs_list: Vec::with_capacity(24),
            avg_vs: 0.0,
            use_target_vel: false,
            ttl: 0,
            x: [0.0; 4],
            p: model.p0,
            vs_filt: [0.0; 5],
            vd_filt: [0.0; 5],
        }
    }

    /// `target_velocity`. The index formula is the original's, including its modulo by track
    /// length rather than by the number of waypoints. `None` where Python raises `IndexError`.
    fn target_velocity(&self, track_length: f64, ratio: f64, waypoints: &[Wpnt]) -> Option<f64> {
        let idx = py_mod(self.x[0] * 10.0, track_length) as usize;
        waypoints.get(idx).map(|w| ratio * w.vx_mps)
    }

    fn predict(&mut self, ctx: &Ctx) {
        let p = ctx.params;
        let u1 = if self.use_target_vel {
            // An out-of-range index would raise in Python. No acceleration term is the safe stand-in.
            match self.target_velocity(ctx.track_length, p.ratio_to_glob_path, ctx.waypoints) {
                Some(target) => p.P_vs * (target - self.x[1]),
                None => 0.0,
            }
        } else {
            0.0
        };
        let u = [0.0, u1, -p.P_d * self.x[2], -p.P_vd * self.x[3]];
        let fx = mul_vec(&ctx.model.f, &self.x);
        for i in 0..4 {
            self.x[i] = fx[i] + u[i];
        }
        self.p = add(
            &mul(&mul(&ctx.model.f, &self.p), &ctx.model.f_t),
            &ctx.model.q,
        );
        self.x[0] = normalize_s(self.x[0], ctx.track_length);
    }

    /// `update`. With a singular innovation covariance (only reachable with all-zero measurement
    /// variances) numpy raises and kills the timer; here the filter just skips the correction.
    fn update(&mut self, meas_s: &[f64], meas_d: &[f64], ctx: &Ctx) {
        let l = ctx.track_length;
        let rate = ctx.params.rate_tracking;
        let n = meas_s.len();
        let ds1 = normalize_s(meas_s[n - 1] - meas_s[n - 2], l);
        let ds2 = normalize_s(meas_s[n - 2] - meas_s[n - 3], l);
        let vs = (2.0 / 3.0 * ds1 * rate) + (1.0 / 3.0 * ds2 * rate);

        // Written as in the original: a NaN speed fails the gate.
        #[allow(clippy::nonminimal_bool)]
        if !(vs > -1.0 && vs < 8.0) {
            self.is_initialised = false;
            return;
        }

        let z = [
            normalize_s(meas_s[n - 1], l),
            vs,
            meas_d[n - 1],
            (meas_d[n - 1] - meas_d[n - 2]) * rate,
        ];

        let s = add(&self.p, &ctx.model.r);
        if let Some(s_inv) = invert(&s) {
            let k = mul(&self.p, &s_inv);
            let hx = [normalize_s(self.x[0], l), self.x[1], self.x[2], self.x[3]];
            let mut y = [z[0] - hx[0], z[1] - hx[1], z[2] - hx[2], z[3] - hx[3]];
            y[0] = normalize_s(y[0], l);
            let correction = mul_vec(&k, &y);
            for i in 0..4 {
                self.x[i] += correction[i];
            }
            let mut i_kh = IDENTITY;
            for i in 0..4 {
                for j in 0..4 {
                    i_kh[i][j] -= k[i][j];
                }
            }
            let a = mul(&mul(&i_kh, &self.p), &transpose(&i_kh));
            let b = mul(&mul(&k, &ctx.model.r), &transpose(&k));
            self.p = add(&a, &b);
        }
        self.x[0] = normalize_s(self.x[0], l);

        self.vs_list.push(self.x[1]);
        if self.vs_list.len() > 20 {
            let excess = self.vs_list.len() - 10;
            self.vs_list.drain(..excess);
        }

        self.avg_vs = self.vs_list.iter().sum::<f64>() / self.vs_list.len() as f64;

        // `a[0] = v; a[1:] = a[:-1]`: the new value ends up in the first two slots.
        self.vs_filt[0] = self.x[1];
        self.vs_filt.copy_within(0..4, 1);
        self.vd_filt[0] = self.x[3];
        self.vd_filt.copy_within(0..4, 1);

        if self.vs_list.len() >= 10 {
            self.vs_list.remove(0);
        }
        self.vs_list.push(self.x[1]);
    }
}

/// `ObstacleSD`.
#[derive(Debug, Clone)]
pub struct ObstacleSD {
    pub id: i32,
    pub measurments_s: Vec<f64>,
    pub measurments_d: Vec<f64>,
    pub mean: [f64; 2],
    pub static_count: i64,
    pub total_count: i64,
    pub nb_meas: i64,
    pub ttl: i64,
    pub is_in_front: bool,
    pub current_lap: i64,
    /// `None` until enough measurements exist; then `Some(true)` for static.
    pub static_flag: Option<bool>,
    pub size: f64,
    pub is_visible: bool,
    pub dynamic_state: OpponentState,
}

impl ObstacleSD {
    fn update_mean(&mut self, track_length: f64) {
        let last_s = self.measurments_s[self.measurments_s.len() - 1];
        let last_d = self.measurments_d[self.measurments_d.len() - 1];
        if self.nb_meas == 0 {
            self.mean = [last_s, last_d];
        } else {
            use std::f64::consts::PI;
            let n = self.nb_meas as f64;
            self.mean[1] = (self.mean[1] * n + last_d) / (n + 1.0);
            let previous_mean_rad = self.mean[0] * 2.0 * PI / track_length;
            let current_meas_rad = last_s * 2.0 * PI / track_length;
            let cos_mean = (previous_mean_rad.cos() * n + current_meas_rad.cos()) / (n + 1.0);
            let sin_mean = (previous_mean_rad.sin() * n + current_meas_rad.sin()) / (n + 1.0);
            let mean_s = sin_mean.atan2(cos_mean) * track_length / 2.0 / PI;
            self.mean[0] = if mean_s >= 0.0 {
                mean_s
            } else {
                mean_s + track_length
            };
        }
    }

    fn std_s(&self, track_length: f64) -> f64 {
        let mean_s = self.mean[0];
        let sum: f64 = self
            .measurments_s
            .iter()
            .map(|&s| {
                let e = normalize_s(s - mean_s, track_length);
                e * e
            })
            .sum();
        (sum / self.measurments_s.len() as f64).sqrt()
    }

    fn std_d(&self) -> f64 {
        let n = self.measurments_d.len() as f64;
        let mean = self.measurments_d.iter().sum::<f64>() / n;
        let var = self
            .measurments_d
            .iter()
            .map(|&d| (d - mean) * (d - mean))
            .sum::<f64>()
            / n;
        var.sqrt()
    }

    fn is_static(&mut self, track_length: f64, p: &TrackerParams) {
        if self.nb_meas > p.min_nb_meas {
            let std_s = self.std_s(track_length);
            let std_d = self.std_d();
            if std_s < p.min_std && std_d < p.min_std {
                self.static_count += 1;
            } else if std_s > p.max_std || std_d > p.max_std {
                self.static_count = 0;
            }
            self.total_count += 1;
            self.static_flag = Some(self.static_count as f64 / self.total_count as f64 >= 0.5);
        } else {
            self.static_flag = None;
        }
    }
}

/// The fields of a measured obstacle that the tracker reads.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Meas {
    s_center: f64,
    d_center: f64,
    size: f64,
}

/// Borrowed context for filter steps, replacing the original's class attributes.
struct Ctx<'a> {
    params: &'a TrackerParams,
    model: &'a KfModel,
    track_length: f64,
    waypoints: &'a [Wpnt],
}

/// What one timer tick publishes.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TrackerOutput {
    pub stamp: f64,
    /// `/tracking/obstacles`.
    pub obstacles: Vec<Obstacle>,
    /// `/tracking/raw_obstacles`.
    pub raw_obstacles: Vec<Obstacle>,
}

/// `StaticDynamic`, the tracking node.
pub struct StaticDynamic {
    pub params: TrackerParams,
    model: KfModel,
    meas_obstacles: Vec<Meas>,
    meas_copy: Vec<Meas>,
    tracked_obstacles: Vec<ObstacleSD>,
    removal_list: Vec<i32>,
    car_s: Option<f64>,
    car_position: Option<[f64; 2]>,
    car_orientation: Option<[f64; 2]>,
    last_car_s: f64,
    current_lap: i64,
    globalpath: Vec<Wpnt>,
    track_length: Option<f64>,
    current_stamp: Option<f64>,
    scans: Option<Vec<f64>>,
    current_id: i32,
    converter: Option<FrenetConverter>,
    output: TrackerOutput,
}

impl StaticDynamic {
    pub fn new(params: TrackerParams) -> Self {
        Self {
            model: KfModel::new(&params),
            params,
            meas_obstacles: Vec::new(),
            meas_copy: Vec::new(),
            tracked_obstacles: Vec::new(),
            removal_list: Vec::new(),
            car_s: None,
            car_position: None,
            car_orientation: None,
            last_car_s: 0.0,
            current_lap: 0,
            globalpath: Vec::new(),
            track_length: None,
            current_stamp: None,
            scans: None,
            current_id: 1,
            converter: None,
            output: TrackerOutput::default(),
        }
    }

    /// `dyn_param_cb`.
    pub fn dyn_param_cb(&mut self, d: DynParams) {
        let p = &mut self.params;
        p.ttl_dynamic = d.ttl_dynamic;
        p.ratio_to_glob_path = d.ratio_to_glob_path;
        p.ttl_static = d.ttl_static;
        p.min_nb_meas = d.min_nb_meas;
        p.dist_deletion = d.dist_deletion;
        p.dist_infront = d.dist_infront;
        p.min_std = d.min_std;
        p.max_std = d.max_std;
        p.vs_reset = d.vs_reset;
        p.aggro_multi = d.aggro_multi;
        p.debug_mode = d.debug_mode;
        p.publish_static = d.publish_static;
        p.noMemoryMode = d.noMemoryMode;
    }

    /// `obstacleCallback` on `/detect/raw_obstacles`.
    pub fn obstacle_callback(&mut self, stamp: f64, obstacles: &[Obstacle]) {
        self.meas_obstacles.clear();
        self.meas_obstacles.extend(obstacles.iter().map(|o| Meas {
            s_center: o.s_center,
            d_center: o.d_center,
            size: o.size,
        }));
        self.current_stamp = Some(stamp);
    }

    /// `pathCallback` on `/global_waypoints_scaled`. As in the original, the first path fixes
    /// the track length, the waypoints and the converter; later paths change nothing. An empty or
    /// unusable path raises in Python and is an `Err` here, leaving the tracker waiting.
    pub fn path_callback(&mut self, wpnts: &[Wpnt]) -> Result<(), PerceptionError> {
        if self.converter.is_some() {
            return Ok(());
        }
        let last = wpnts.last().ok_or(PerceptionError::PathTooShort(0))?;
        let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
        let converter = FrenetConverter::new(&x, &y, None)
            .map_err(|e| PerceptionError::Spline(e.to_string()))?;
        self.track_length = Some(last.s_m);
        self.globalpath = wpnts.to_vec();
        self.converter = Some(converter);
        Ok(())
    }

    /// `carStateCallback` on `/car_state/odom_frenet`: `pose.position.x` is `s`.
    pub fn car_state_callback(&mut self, s: f64) {
        self.car_s = Some(s);
    }

    /// `carStateGlobCallback` on `/car_state/odom`. Use [`yaw_from_quaternion`] for the yaw.
    pub fn car_state_glob_callback(&mut self, x: f64, y: f64, yaw: f64) {
        self.car_position = Some([x, y]);
        self.car_orientation = Some([yaw.cos(), yaw.sin()]);
    }

    /// `scansCallback` on `/scan`. Reuses the stored buffer.
    pub fn scans_callback(&mut self, ranges: &[f64]) {
        let scans = self.scans.get_or_insert_with(Vec::new);
        scans.clear();
        scans.extend_from_slice(ranges);
    }

    pub fn tracked_obstacles(&self) -> &[ObstacleSD] {
        &self.tracked_obstacles
    }

    pub fn output(&self) -> &TrackerOutput {
        &self.output
    }

    pub fn converter(&self) -> Option<&FrenetConverter> {
        self.converter.as_ref()
    }

    pub fn track_length(&self) -> Option<f64> {
        self.track_length
    }

    /// The gate at the top of `timer_callback`.
    pub fn ready(&self) -> bool {
        self.track_length.is_some()
            && self.converter.is_some()
            && self.car_s.is_some()
            && self.car_position.is_some()
            && self.car_orientation.is_some()
            && self.current_stamp.is_some()
    }

    pub fn current_lap(&self) -> i64 {
        self.current_lap
    }

    /// `timer_callback`. `None` until the path, the car state, and a first detection have arrived.
    pub fn timer_callback(&mut self) -> Option<&TrackerOutput> {
        if !self.ready() {
            return None;
        }
        self.opponents_predict();
        self.update();
        self.publish_obstacles();
        Some(&self.output)
    }

    /// `opponents_predict`.
    pub fn opponents_predict(&mut self) {
        let Some(track_length) = self.track_length else {
            return;
        };
        let ctx = Ctx {
            params: &self.params,
            model: &self.model,
            track_length,
            waypoints: &self.globalpath,
        };
        for obs in &mut self.tracked_obstacles {
            if obs.dynamic_state.is_initialised {
                obs.dynamic_state.predict(&ctx);
            }
        }
    }

    /// `update`: associates measurements with tracks, ages unmatched tracks, spawns new ones.
    pub fn update(&mut self) {
        let (Some(track_length), Some(car_s), Some(car_position), Some(car_orientation)) = (
            self.track_length,
            self.car_s,
            self.car_position,
            self.car_orientation,
        ) else {
            return;
        };
        std::mem::swap(&mut self.meas_copy, &mut self.meas_obstacles);
        self.meas_obstacles.clear();
        self.meas_obstacles.extend_from_slice(&self.meas_copy);

        // lap_update
        if car_s - self.last_car_s < -track_length / 2.0 {
            self.current_lap += 1;
        }
        self.last_car_s = car_s;

        self.removal_list.clear();
        let mut num_dyn_obs = 0usize;
        let ctx = Ctx {
            params: &self.params,
            model: &self.model,
            track_length,
            waypoints: &self.globalpath,
        };
        let p = ctx.params;

        for i in 0..self.tracked_obstacles.len() {
            let tracked = &mut self.tracked_obstacles[i];
            let meas_idx = verify_position(tracked, &self.meas_copy, track_length, p);
            let mut move_to_front = false;
            if let Some(mi) = meas_idx {
                let meas = self.meas_copy[mi];
                update_tracked_obstacle(tracked, meas, self.current_lap, track_length, p);
                if tracked.static_flag == Some(false) {
                    if tracked.dynamic_state.is_initialised {
                        tracked.dynamic_state.use_target_vel = false;
                        if tracked.dynamic_state.avg_vs < p.vs_reset
                            && tracked.dynamic_state.vs_list.len() > 10
                            && p.publish_static
                        {
                            tracked.dynamic_state.is_initialised = false;
                            tracked.static_flag = Some(true);
                            tracked.static_count = 0;
                            tracked.total_count = 0;
                            tracked.nb_meas = 0;
                        } else {
                            let ObstacleSD {
                                measurments_s,
                                measurments_d,
                                dynamic_state,
                                ..
                            } = tracked;
                            dynamic_state.update(measurments_s, measurments_d, &ctx);
                            dynamic_state.ttl = p.ttl_dynamic;
                        }
                    } else {
                        initialize_dynamic_obstacle(tracked, track_length, p);
                    }
                    // The `vs_reset` branch above may have just made it static, which keeps `ttl_static`.
                    if p.fix_ttl_dynamic && tracked.static_flag == Some(false) {
                        tracked.ttl = p.ttl_dynamic;
                    }
                    move_to_front = true;
                }
                self.meas_copy.remove(mi);
            } else if tracked.ttl <= 0 {
                if tracked.static_flag == Some(false) {
                    tracked.dynamic_state.use_target_vel = true;
                }
                self.removal_list.push(tracked.id);
            } else if tracked.static_flag.is_none() {
                tracked.ttl -= 1;
            } else {
                let last_s = tracked.measurments_s[tracked.measurments_s.len() - 1];
                let dist_in_front = normalize_s(last_s - car_s, track_length);
                tracked.is_in_front = 0.0 < dist_in_front && dist_in_front < p.dist_infront;
                let distance_obstacle_car = py_mod(last_s - car_s, track_length);
                let is_static = tracked.static_flag == Some(true);

                if is_static && p.noMemoryMode {
                    tracked.ttl -= 1;
                } else if distance_obstacle_car < p.dist_deletion && is_static {
                    // In Python a raised exception here would `continue` and skip the dynamic
                    // ttl below. `get_cartesian` has no failing path in Rust, nor in practice
                    // in Python, where NaN input yields NaN rather than an exception.
                    let visible = match self.converter.as_ref() {
                        Some(conv) => {
                            let (x, y) = conv.get_cartesian(tracked.mean[0], tracked.mean[1]);
                            let vec = [x - car_position[0], y - car_position[1]];
                            check_in_field_of_view(vec, car_orientation, self.scans.as_deref())
                        }
                        None => false,
                    };
                    if visible {
                        tracked.ttl -= 1;
                        tracked.is_visible = true;
                    } else {
                        tracked.is_visible = false;
                    }
                } else if !is_static {
                    tracked.ttl -= 1;
                } else {
                    tracked.is_visible = false;
                }
            }

            if tracked.dynamic_state.is_initialised {
                if tracked.dynamic_state.ttl <= 0 {
                    tracked.dynamic_state.is_initialised = false;
                    tracked.dynamic_state.use_target_vel = false;
                } else {
                    tracked.dynamic_state.ttl -= 1;
                }
            }

            // `remove` + `insert(num_dyn_obs, ...)` during iteration. `num_dyn_obs <= i` always,
            // so the elements after `i` stay put and the Python iterator still visits each once.
            if move_to_front {
                self.tracked_obstacles[num_dyn_obs..=i].rotate_right(1);
                num_dyn_obs += 1;
            }
        }

        let removal = &self.removal_list;
        if !removal.is_empty() {
            self.tracked_obstacles.retain(|o| !removal.contains(&o.id));
        }

        for meas in &self.meas_copy {
            let mut measurments_s = Vec::with_capacity(32);
            let mut measurments_d = Vec::with_capacity(32);
            measurments_s.push(meas.s_center);
            measurments_d.push(meas.d_center);
            self.tracked_obstacles.push(ObstacleSD {
                id: self.current_id,
                measurments_s,
                measurments_d,
                mean: [meas.s_center, meas.d_center],
                static_count: 0,
                total_count: 0,
                nb_meas: 0,
                ttl: p.ttl_static,
                is_in_front: true,
                current_lap: self.current_lap,
                static_flag: None,
                size: meas.size,
                is_visible: true,
                dynamic_state: OpponentState::new(&self.model),
            });
            self.current_id += 1;
        }
    }

    /// `publishObstacles`.
    pub fn publish_obstacles(&mut self) {
        let (Some(l), Some(conv)) = (self.track_length, self.converter.as_ref()) else {
            return;
        };
        self.output.stamp = self.current_stamp.unwrap_or_default();
        self.output.obstacles.clear();
        self.output.raw_obstacles.clear();
        let publish_static = self.params.publish_static;
        for obs in &self.tracked_obstacles {
            let mut msg = Obstacle {
                id: obs.id,
                size: obs.size,
                is_static: true,
                is_visible: obs.is_visible,
                ..Default::default()
            };
            let ds = &obs.dynamic_state;
            let mut to_estimated = false;
            match obs.static_flag {
                None => {
                    msg.s_center = py_mod(obs.measurments_s[obs.measurments_s.len() - 1], l);
                    msg.d_center = obs.measurments_d[obs.measurments_d.len() - 1];
                }
                Some(true) => {
                    msg.s_center = obs.mean[0];
                    msg.d_center = obs.mean[1];
                }
                Some(false) if ds.is_initialised && ds.p[0][0] < self.params.var_pub => {
                    msg.id = ds.id;
                    msg.size = ds.size;
                    msg.vs = ds.vs_filt.iter().sum::<f64>() / 5.0;
                    msg.vd = ds.vd_filt.iter().sum::<f64>() / 5.0;
                    msg.is_static = false;
                    msg.is_visible = true;
                    msg.s_center = py_mod(ds.x[0], l);
                    msg.d_center = ds.x[2];
                    msg.s_var = ds.p[0][0];
                    msg.vs_var = ds.p[1][1];
                    msg.d_var = ds.p[2][2];
                    msg.vd_var = ds.p[3][3];
                    to_estimated = true;
                }
                // Variance over `var_pub`: the message keeps its default s = 0, d = 0 (bug T4).
                Some(false) if ds.is_initialised => {
                    if self.params.fix_invalid_position {
                        msg.s_center = py_mod(obs.measurments_s[obs.measurments_s.len() - 1], l);
                        msg.d_center = obs.measurments_d[obs.measurments_d.len() - 1];
                    }
                }
                Some(false) => {
                    msg.s_center = py_mod(obs.measurments_s[obs.measurments_s.len() - 1], l);
                    msg.d_center = obs.measurments_d[obs.measurments_d.len() - 1];
                }
            }
            if self.params.fix_static_flag && obs.static_flag == Some(false) {
                msg.is_static = false;
            }
            msg.s_start = py_mod(msg.s_center - msg.size / 2.0, l);
            msg.s_end = py_mod(msg.s_center + msg.size / 2.0, l);
            msg.d_right = msg.d_center - msg.size / 2.0;
            msg.d_left = msg.d_center + msg.size / 2.0;
            let (x, y) = conv.get_cartesian(msg.s_center, msg.d_center);
            msg.x_m = x;
            msg.y_m = y;

            // A published dynamic obstacle goes into both arrays: the original appends it to
            // `obstacle_array` above and then reaches the final `else`.
            if obs.static_flag == Some(true) && publish_static {
                self.output.obstacles.push(msg);
            } else if to_estimated {
                self.output.obstacles.push(msg.clone());
                self.output.raw_obstacles.push(msg);
            } else {
                self.output.raw_obstacles.push(msg);
            }
        }
    }

    /// `save_yaml`: replaces only the `tracking:` block. Like the original, it omits `measure`
    /// and `from_bag`, so those two keys disappear from the file.
    pub fn save_yaml(&self, path: impl AsRef<Path>) -> Result<(), PerceptionError> {
        let path = path.as_ref();
        let p = &self.params;
        let mut root = read_yaml_or_empty(path)?;
        let mut block = Mapping::new();
        let mut put = |k: &str, v: Value| {
            block.insert(Value::from(k), v);
        };
        put("rate_tracking", Value::from(p.rate_tracking as i64));
        put("P_vs", Value::from(p.P_vs));
        put("P_d", Value::from(p.P_d));
        put("P_vd", Value::from(p.P_vd));
        put("measurment_var_s", Value::from(p.measurment_var_s));
        put("measurment_var_d", Value::from(p.measurment_var_d));
        put("measurment_var_vs", Value::from(p.measurment_var_vs));
        put("measurment_var_vd", Value::from(p.measurment_var_vd));
        put("process_var_vs", Value::from(p.process_var_vs));
        put("process_var_vd", Value::from(p.process_var_vd));
        put("max_dist", Value::from(p.max_dist));
        put("var_pub", Value::from(p.var_pub));
        put("aggro_multi", Value::from(p.aggro_multi));
        put("dist_deletion", Value::from(p.dist_deletion));
        put("dist_infront", Value::from(p.dist_infront));
        put("max_std", Value::from(p.max_std));
        put("min_std", Value::from(p.min_std));
        put("min_nb_meas", Value::from(p.min_nb_meas));
        put("noMemoryMode", Value::from(p.noMemoryMode));
        put("debug_mode", Value::from(p.debug_mode));
        put("publish_static", Value::from(p.publish_static));
        put("ratio_to_glob_path", Value::from(p.ratio_to_glob_path));
        put("ttl_dynamic", Value::from(p.ttl_dynamic));
        put("ttl_static", Value::from(p.ttl_static));
        put("vs_reset", Value::from(p.vs_reset));
        put("save_params", Value::from(false));
        // Written only when set, so that with all flags off the file is what it was before them.
        for (name, on) in [
            ("fix_ttl_dynamic", p.fix_ttl_dynamic),
            ("fix_invalid_position", p.fix_invalid_position),
            ("fix_static_flag", p.fix_static_flag),
        ] {
            if on {
                put(name, Value::from(true));
            }
        }
        write_block(path, &mut root, "tracking", block)
    }
}

/// Yaw as `transforms3d.euler.quat2euler(q)[2]` computes it for the default `sxyz` axes.
pub fn yaw_from_quaternion(w: f64, x: f64, y: f64, z: f64) -> f64 {
    let nq = w * w + x * x + y * y + z * z;
    if nq < f64::EPSILON {
        return 0.0;
    }
    let s = 2.0 / nq;
    let m00 = 1.0 - (y * (y * s) + z * (z * s));
    let m10 = x * (y * s) + w * (z * s);
    let cy = (m00 * m00 + m10 * m10).sqrt();
    if cy > f64::EPSILON * 4.0 {
        m10.atan2(m00)
    } else {
        0.0
    }
}

fn get_closest_pos(
    max_dist: f64,
    position: [f64; 2],
    meas: &[Meas],
    track_length: f64,
) -> Option<usize> {
    let mut best: Option<(usize, f64)> = None;
    for (i, m) in meas.iter().enumerate() {
        let ds = normalize_s(position[0] - m.s_center, track_length);
        let dd = position[1] - m.d_center;
        let dist = ds.hypot(dd);
        if dist < max_dist && best.is_none_or(|(_, b)| dist < b) {
            best = Some((i, dist));
        }
    }
    best.map(|(i, _)| i)
}

/// `verify_position`: index of the nearest measurement within the gate, if any.
fn verify_position(
    obstacle: &ObstacleSD,
    meas: &[Meas],
    track_length: f64,
    p: &TrackerParams,
) -> Option<usize> {
    let moving = obstacle.static_flag == Some(false);
    let (max_dist, position) = if moving {
        let x = &obstacle.dynamic_state.x;
        (
            p.max_dist * p.aggro_multi,
            [py_mod(x[0], track_length), x[2]],
        )
    } else {
        (p.max_dist, obstacle.mean)
    };
    let found = get_closest_pos(max_dist, position, meas, track_length);
    if found.is_none() && moving {
        return get_closest_pos(max_dist, obstacle.mean, meas, track_length);
    }
    found
}

fn update_tracked_obstacle(
    tracked: &mut ObstacleSD,
    meas: Meas,
    current_lap: i64,
    track_length: f64,
    p: &TrackerParams,
) {
    tracked.measurments_s.push(meas.s_center);
    tracked.measurments_d.push(meas.d_center);
    if tracked.measurments_s.len() > 30 {
        let excess = tracked.measurments_s.len() - 20;
        tracked.measurments_s.drain(..excess);
        tracked.measurments_d.drain(..excess);
    }
    tracked.update_mean(track_length);
    tracked.nb_meas += 1;
    tracked.is_in_front = true;
    tracked.is_visible = true;
    tracked.current_lap = current_lap;
    tracked.size = meas.size;
    tracked.is_static(track_length, p);
    tracked.ttl = p.ttl_static;
}

fn initialize_dynamic_obstacle(tracked: &mut ObstacleSD, track_length: f64, p: &TrackerParams) {
    let n = tracked.measurments_s.len();
    let rate = p.rate_tracking;
    let ds = normalize_s(
        tracked.measurments_s[n - 1] - tracked.measurments_s[n - 2],
        track_length,
    );
    let d = &tracked.measurments_d;
    tracked.dynamic_state.x = [
        tracked.measurments_s[n - 1],
        ds * rate,
        d[n - 1],
        (d[n - 1] - d[n - 2]) * rate,
    ];
    let state = &mut tracked.dynamic_state;
    state.is_initialised = true;
    state.id = tracked.id;
    state.ttl = p.ttl_dynamic;
    state.size = tracked.size;
    state.avg_vs = 0.0;
    state.vs_list.clear();
}

/// `angle_to_obs`, in degrees with 135 straight ahead.
fn angle_to_obs(vec_to_obstacle: [f64; 2], car_orientation: [f64; 2]) -> f64 {
    let vn =
        (vec_to_obstacle[0] * vec_to_obstacle[0] + vec_to_obstacle[1] * vec_to_obstacle[1]).sqrt();
    let cn =
        (car_orientation[0] * car_orientation[0] + car_orientation[1] * car_orientation[1]).sqrt();
    let v = [vec_to_obstacle[0] / vn, vec_to_obstacle[1] / vn];
    let c = [car_orientation[0] / cn, car_orientation[1] / cn];
    let mut theta = c[1].atan2(c[0]);
    if theta < 0.0 {
        theta += 2.0 * std::f64::consts::PI;
    }
    let (sin, cos) = (theta.sin(), theta.cos());
    let rot = [cos * v[0] + sin * v[1], -sin * v[0] + cos * v[1]];
    135.0 + rot[1].atan2(rot[0]).to_degrees()
}

/// `check_in_field_of_view`. Where Python raises, this returns `false`: no scan yet (`TypeError`),
/// the car exactly on the obstacle (`int(round(nan))`), and a slice that comes out empty
/// (`min([])`).
fn check_in_field_of_view(vec: [f64; 2], car_orientation: [f64; 2], scans: Option<&[f64]>) -> bool {
    let Some(scans) = scans else {
        return false;
    };
    let dist_to_obs = (vec[0] * vec[0] + vec[1] * vec[1]).sqrt();
    let angle = angle_to_obs(vec, car_orientation);
    if angle.is_nan() {
        return false;
    }
    let max_angle = scans.len() as i64 - 1;
    let fov = (max_angle as f64 / 4.0) as i64;
    let half = fov as f64 / 2.0;
    if angle > 135.0 + half || angle < 135.0 - half {
        return false;
    }
    let removed_deg = 135 - (fov as f64 / 2.0) as i64;
    let idx = (4.0 * (angle - removed_deg as f64)).round_ties_even() as i64;
    if idx < 0 || idx > max_angle {
        return false;
    }
    let lo = (idx - 4).max(0) as usize;
    let hi = (idx + 4).min(max_angle) as usize;
    if lo >= hi {
        return false;
    }
    // Python's `min`: the first element wins unless a later one is strictly smaller.
    let mut smallest = scans[lo];
    for &r in &scans[lo + 1..hi] {
        if r < smallest {
            smallest = r;
        }
    }
    dist_to_obs < smallest
}

/// Direct access to one filter, for fixtures of `Opponent_state` outside a full tracker run.
#[doc(hidden)]
pub struct FilterProbe {
    params: TrackerParams,
    model: KfModel,
    pub state: OpponentState,
    waypoints: Vec<Wpnt>,
    track_length: f64,
}

impl FilterProbe {
    pub fn new(params: TrackerParams, waypoints: Vec<Wpnt>, track_length: f64) -> Self {
        let model = KfModel::new(&params);
        let state = OpponentState::new(&model);
        Self {
            params,
            model,
            state,
            waypoints,
            track_length,
        }
    }

    pub fn predict(&mut self) {
        let ctx = Ctx {
            params: &self.params,
            model: &self.model,
            track_length: self.track_length,
            waypoints: &self.waypoints,
        };
        self.state.predict(&ctx);
    }

    pub fn update(&mut self, meas_s: &[f64], meas_d: &[f64]) {
        let ctx = Ctx {
            params: &self.params,
            model: &self.model,
            track_length: self.track_length,
            waypoints: &self.waypoints,
        };
        self.state.update(meas_s, meas_d, &ctx);
    }
}
