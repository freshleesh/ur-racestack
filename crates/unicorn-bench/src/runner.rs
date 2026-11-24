//! Scenarios and the closed-loop episode runner.
//!
//! Protocol (Evans et al., "Unifying F1TENTH Autonomous Racing: Survey, Methods and
//! Benchmarks", arXiv 2402.18558): each seed starts the ego at a uniformly random
//! position on the centreline, heading along it, from rest. An episode ends when the
//! ego has driven `laps` laps (measured as progress along the reference line from its
//! start), collides, or times out.

use crate::tracks::Track;
use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rand_distr::Distribution;
use serde::Serialize;
use serde_json::{json, Value};
use std::sync::Arc;
use std::time::Instant;
use unicorn_core::msgs::{LaserScan, Obstacle, Odom};
use unicorn_core::{FrenetConverter, Wpnt};
use unicorn_sim::{GridMap, Integrator, Simulator, SimulatorConfig};
use unicorn_zoo::simio::{laser_scan_for, odom_from_state, SIM_LASER_X};
use unicorn_zoo::{Driver, DriverSpec, FrenetState, Obs, RegistryError, SlotCtx, TruthObject};

/// Every driver: learned policies (`unicorn-zoo-learn`), the full stack (`unicorn`), and
/// the zoo registry.
pub fn build_all(spec: &DriverSpec) -> Result<(Driver, Value), RegistryError> {
    if let Some(r) = unicorn_next::build(spec, build_all) {
        return r;
    }
    match unicorn_zoo_learn::build_learned(spec) {
        Some(r) => r,
        None => unicorn_zoo_stack::build_any_driver(spec),
    }
}

/// Builds a driver from a spec; the default also knows the full-stack `unicorn` driver.
pub type Builder = fn(&DriverSpec) -> Result<(Driver, Value), RegistryError>;

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Scenario {
    TimeTrial,
    StaticObstacles {
        count: usize,
        length: f64,
        width: f64,
    },
    SlowOpponent {
        k: f64,
        gap: f64,
    },
    /// Two drivers, both from rest on the raceline, the leader `gap` metres ahead. Each
    /// pairing is run with the ego ahead and behind (symmetric starts).
    HeadToHead {
        gap: f64,
        ego_ahead: bool,
    },
    /// Head-to-head from a staggered grid: the leader `gap` metres ahead and `lateral`
    /// metres left of the raceline, the follower `lateral` metres right of it.
    Grid {
        gap: f64,
        lateral: f64,
        ego_ahead: bool,
        /// Clamp the lateral offset to the track width (grid v2). v1 (false) could spawn
        /// a car in the wall on narrow tracks; kept for reproducibility.
        clamp: bool,
    },
    /// A scripted defending opponent (`defend`, unicorn-next) at `k` × the reference
    /// speed: when a car is within `trigger` metres behind it, it moves `cover` metres
    /// towards the inside of the next corner.
    Defender {
        k: f64,
        gap: f64,
        trigger: f64,
        cover: f64,
        /// Defender script version (`defend.rs`): 1 or 2.
        version: u8,
    },
}

impl Scenario {
    pub fn id(&self) -> String {
        match self {
            Scenario::TimeTrial => "time_trial".into(),
            Scenario::StaticObstacles { count, .. } => format!("static_obs{count}"),
            Scenario::SlowOpponent { k, .. } => format!("opp_k{k}"),
            Scenario::HeadToHead { ego_ahead, .. } => {
                if *ego_ahead {
                    "h2h_lead".into()
                } else {
                    "h2h_chase".into()
                }
            }
            Scenario::Grid {
                ego_ahead, clamp, ..
            } => {
                let v = if *clamp { "grid2" } else { "grid" };
                if *ego_ahead {
                    format!("{v}_lead")
                } else {
                    format!("{v}_chase")
                }
            }
            Scenario::Defender { k, version, .. } => {
                if *version == 1 {
                    format!("def_k{k}")
                } else {
                    format!("defv{version}_k{k}")
                }
            }
        }
    }

    /// `tt`, `static`, `static:<n>`, `opp:<k>` (also `opp0.5`).
    pub fn parse(s: &str) -> Option<Self> {
        let s = s.trim();
        match s {
            "tt" | "time_trial" => return Some(Scenario::TimeTrial),
            "static" => return Some(Self::static_obs(3)),
            _ => {}
        }
        if let Some(n) = s.strip_prefix("static:") {
            return n.parse().ok().map(Self::static_obs);
        }
        // `def<k>` = defender v2; `defv1_<k>` = the first version (reproducibility).
        let (def_k, version) = if let Some(k) = s.strip_prefix("defv1_") {
            (Some(k), 1)
        } else {
            (s.strip_prefix("def:").or_else(|| s.strip_prefix("def")), 2)
        };
        if let Some(k) = def_k {
            let k: f64 = k.parse().ok()?;
            return (k > 0.0 && k <= 1.5).then_some(Scenario::Defender {
                k,
                gap: 8.0,
                trigger: 3.0,
                cover: 0.4,
                version,
            });
        }
        let k = s.strip_prefix("opp:").or_else(|| s.strip_prefix("opp"))?;
        let k: f64 = k.parse().ok()?;
        (k > 0.0 && k <= 1.5).then_some(Scenario::SlowOpponent { k, gap: 8.0 })
    }

    fn static_obs(count: usize) -> Self {
        Scenario::StaticObstacles {
            count,
            length: 0.5,
            width: 0.3,
        }
    }
}

/// Real-car stress perturbations of the ego (`--rcs key=value,...`; docs/next/RESULTS.md).
/// Zero values disable each one.
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct Rcs {
    /// White Gaussian noise on the pose the ego's driver sees [m], and on its yaw [rad].
    pub pose_noise_m: f64,
    pub yaw_noise_rad: f64,
    /// Correlation time of that noise [s] (first-order Gauss–Markov; 0: white per tick).
    pub pose_tau_s: f64,
    /// Localization jumps: a pose offset of `jump_m · U(0.5, 1)` in a random direction,
    /// arriving at `jump_rate_hz`, decaying with a 1 s time constant (re-localization).
    pub jump_m: f64,
    pub jump_rate_hz: f64,
    /// Pose lag: the driver sees the pose from this many physics steps ago.
    pub pose_lag_steps: usize,
    /// Steering offset added to the applied steering [rad].
    pub steer_offset_rad: f64,
    /// Servo slew rate as a fraction of nominal (sim side; drivers keep nominal).
    pub steer_rate_scale: f64,
    /// First-order lag of the applied speed command [s].
    pub speed_lag_s: f64,
    /// Lidar: fraction of beams dropped (max range) and of false short returns per scan.
    pub dropout: f64,
    pub false_returns: f64,
    /// Scan rate seen by the driver [Hz] (0: every control tick).
    pub scan_hz: f64,
    /// Odometry lateral velocity: white noise σ [m/s], a bias [m/s] with the sign of the
    /// yaw rate (a localizer's pose differencing in corners), or `vy` reported as 0 (as the
    /// live ROS sim does).
    pub vy_noise: f64,
    pub vy_bias: f64,
    pub vy_zero: bool,
    /// Odometry speed scale error (reported `vx` = scale · true): `odom_vscale` with the
    /// platform regulating its true speed (a localizer re-publishing wheel speed), or
    /// `vesc_scale` with the platform regulating the reported speed, as a VESC regulates
    /// its own ERPM (the commanded speed is then also reached only up to the scale).
    pub odom_vscale: f64,
    pub vesc_scale: f64,
}

impl Rcs {
    /// Parses `key=value,...`: pose_noise (m), yaw_noise_deg, pose_tau_ms, jump (m), jump_rate (Hz),
    /// pose_lag_ms, steer_offset_deg, steer_rate (fraction), speed_lag_ms, dropout,
    /// false_returns, scan_hz, vy_noise (m/s), vy_bias (m/s), vy_zero (0/1),
    /// odom_vscale, vesc_scale (scale factors).
    pub fn parse(s: &str, dt: f64) -> Result<Self, String> {
        let mut r = Rcs::default();
        for kv in s.split(',').map(str::trim).filter(|x| !x.is_empty()) {
            let (k, v) = kv.split_once('=').ok_or(format!("bad rcs item {kv:?}"))?;
            let v: f64 = v.parse().map_err(|_| format!("bad rcs value {kv:?}"))?;
            match k {
                "pose_noise" => r.pose_noise_m = v,
                "yaw_noise_deg" => r.yaw_noise_rad = v.to_radians(),
                "pose_tau_ms" => r.pose_tau_s = v / 1000.0,
                "jump" => r.jump_m = v,
                "jump_rate" => r.jump_rate_hz = v,
                "pose_lag_ms" => r.pose_lag_steps = (v / 1000.0 / dt).round() as usize,
                "steer_offset_deg" => r.steer_offset_rad = v.to_radians(),
                "steer_rate" => r.steer_rate_scale = v,
                "speed_lag_ms" => r.speed_lag_s = v / 1000.0,
                "dropout" => r.dropout = v,
                "false_returns" => r.false_returns = v,
                "scan_hz" => r.scan_hz = v,
                "vy_noise" => r.vy_noise = v,
                "vy_bias" => r.vy_bias = v,
                "vy_zero" => r.vy_zero = v != 0.0,
                "odom_vscale" => r.odom_vscale = v,
                "vesc_scale" => r.vesc_scale = v,
                _ => return Err(format!("unknown rcs key {k:?}")),
            }
        }
        Ok(r)
    }
}

#[derive(Debug, Clone)]
pub struct BenchConfig {
    pub sim: SimulatorConfig,
    pub ctrl_hz: f64,
    pub laps: usize,
    /// Timeout = max(timeout_factor * laps * est_lap_time, laps * length / timeout_min_speed).
    pub timeout_factor: f64,
    pub timeout_min_speed: f64,
    /// `|steer| >= saturation_frac * s_max` counts as saturated.
    pub saturation_frac: f64,
    pub opponent: DriverSpec,
    /// Keep a per-control-tick trace in the record (`trace`), for debugging.
    pub record_trace: bool,
    /// Start every episode at this `s` on the start line instead of a seeded random one
    /// (e.g. a live spawn pose), for launch studies.
    pub fixed_start_s: Option<f64>,
    pub builder: Builder,
    /// Actuation delay: commands reach the sim this many physics steps after the driver
    /// produced them (on top of the sim's own two-step steering delay).
    pub cmd_delay_steps: usize,
    /// Extra random actuation delay per command, uniform in `0..=cmd_delay_jitter_steps`
    /// physics steps on top of `cmd_delay_steps` (live-like timing jitter).
    pub cmd_delay_jitter_steps: usize,
    /// The drivers see the scan from this many physics steps ago (stamped accordingly),
    /// with the current pose: live-like scan/pose time skew.
    pub scan_skew_steps: usize,
    /// Real-car stress perturbations of the ego.
    pub rcs: Rcs,
    /// Vehicle parameters the drivers are told about. `None` gives them the sim's. The
    /// robustness sweep changes the sim's friction but keeps this nominal, so no driver
    /// knows the true μ.
    pub driver_vehicle: Option<unicorn_sim::VehicleParams>,
    /// Extra Gaussian noise on the scan the drivers see [m], on top of the sim's.
    pub obs_noise_std: f64,
    /// Write a UR Pitwall replay file per episode into this directory.
    pub pitwall_dir: Option<std::path::PathBuf>,
}

impl Default for BenchConfig {
    fn default() -> Self {
        Self {
            sim: SimulatorConfig {
                time_step: 0.01,
                // The stack's scan (`race.rs` SCAN_BEAMS); the ABD+KF tracker's field-of-view
                // check assumes it.
                num_beams: 2160,
                ..Default::default()
            },
            ctrl_hz: 50.0,
            laps: 1,
            timeout_factor: 3.0,
            timeout_min_speed: 1.0,
            saturation_frac: 0.95,
            opponent: DriverSpec::parse(r#"pp:{"lookahead":1.0,"lookahead_time":0.3}"#)
                .expect("valid opponent spec"),
            record_trace: false,
            fixed_start_s: None,
            builder: build_all,
            cmd_delay_steps: 0,
            cmd_delay_jitter_steps: 0,
            scan_skew_steps: 0,
            rcs: Rcs::default(),
            driver_vehicle: None,
            obs_noise_std: 0.0,
            pitwall_dir: None,
        }
    }
}

impl BenchConfig {
    pub fn to_json(&self) -> Value {
        let s = &self.sim;
        let p = &s.params;
        json!({
            "time_step": s.time_step,
            "num_beams": s.num_beams,
            "fov": s.fov,
            "scan_noise_std": s.scan_noise_std,
            "integrator": match s.integrator { Integrator::Rk4 => "rk4", Integrator::Euler => "euler" },
            "sim_seed_base": s.seed,
            "ctrl_hz": self.ctrl_hz,
            "laps": self.laps,
            "timeout_factor": self.timeout_factor,
            "timeout_min_speed": self.timeout_min_speed,
            "saturation_frac": self.saturation_frac,
            "cmd_delay_steps": self.cmd_delay_steps,
            "obs_noise_std": self.obs_noise_std,
            "cmd_delay_ms": self.cmd_delay_steps as f64 * s.time_step * 1000.0,
            "cmd_delay_jitter_ms": self.cmd_delay_jitter_steps as f64 * s.time_step * 1000.0,
            "scan_skew_ms": self.scan_skew_steps as f64 * s.time_step * 1000.0,
            "rcs": self.rcs,
            "driver_vehicle_mu": self.driver_vehicle.map(|v| v.mu),
            "vehicle": {
                "mu": p.mu, "C_Sf": p.c_sf, "C_Sr": p.c_sr, "lf": p.lf, "lr": p.lr, "h": p.h,
                "m": p.m, "I": p.i, "s_min": p.s_min, "s_max": p.s_max, "sv_min": p.sv_min,
                "sv_max": p.sv_max, "v_switch": p.v_switch, "a_max": p.a_max, "v_min": p.v_min,
                "v_max": p.v_max, "width": p.width, "length": p.length,
            },
        })
    }
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct Percentiles {
    pub p50_us: f64,
    pub p95_us: f64,
    pub p99_us: f64,
    pub max_us: f64,
    pub mean_us: f64,
    /// Ticks slower than the control period.
    pub deadline_misses: usize,
}

impl Percentiles {
    pub fn from_ns(mut ns: Vec<u64>, deadline_ns: u64) -> Self {
        if ns.is_empty() {
            return Self::default();
        }
        ns.sort_unstable();
        let n = ns.len();
        let pct = |q: f64| {
            let r = q / 100.0 * (n - 1) as f64;
            let (lo, hi) = (r.floor() as usize, r.ceil() as usize);
            (ns[lo] as f64 + (ns[hi] as f64 - ns[lo] as f64) * (r - lo as f64)) / 1000.0
        };
        Self {
            p50_us: pct(50.0),
            p95_us: pct(95.0),
            p99_us: pct(99.0),
            max_us: ns[n - 1] as f64 / 1000.0,
            mean_us: ns.iter().sum::<u64>() as f64 / n as f64 / 1000.0,
            deadline_misses: ns.iter().filter(|&&t| t > deadline_ns).count(),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Crash {
    /// `wall`, `car` or `obstacle`.
    pub kind: &'static str,
    pub t: f64,
    /// Fraction of the target distance (`laps` laps) covered before the crash.
    pub progress_frac: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct RunRecord {
    pub driver: String,
    pub driver_label: String,
    pub driver_params: Value,
    pub scenario: String,
    pub scenario_params: Scenario,
    pub track: String,
    pub track_source: String,
    pub ref_kind: crate::tracks::RefKind,
    pub ref_length_m: f64,
    pub est_lap_time_s: f64,
    pub seed: u64,
    pub start_s: f64,
    pub completed: bool,
    pub lap_times_s: Vec<f64>,
    pub crash: Option<Crash>,
    pub timeout: bool,
    pub sim_time_s: f64,
    pub progress_frac: f64,
    /// Signed distance along the reference line [m]; negative means wrong way.
    pub progress_m: f64,
    pub avg_speed_mps: f64,
    pub lat_err_rms_m: f64,
    pub lat_err_max_m: f64,
    pub steer_rate_rms_radps: f64,
    pub saturation_frac: f64,
    pub compute: Percentiles,
    pub obstacles: Vec<[f64; 3]>,
    pub opponent_crashed: Option<bool>,
    pub driver_errors: Option<String>,
    /// Detection quality against ground truth, for drivers with a detector.
    pub detection: Option<DetectionStats>,
    /// Driver-reported statistics (the safety filter's intervention counts), if any.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub driver_stats: Option<Value>,
    /// Two-car outcome (slow opponent and head-to-head).
    pub race: Option<RaceStats>,
    pub sim_config: Value,
    pub version: &'static str,
    pub git_sha: Option<String>,
    pub wall_time_s: f64,
    /// `[t, x, y, v, steer_state, steer_cmd, speed_cmd, d]` per control tick, if enabled.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub trace: Vec<[f64; 8]>,
    /// Per traced tick: the behaviour state (if the driver has one) and the detections.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub trace_detail: Vec<(String, Vec<[f64; 4]>)>,
    /// Per traced tick with a second car: `[t, its true speed, the ego's tracked speed of
    /// the nearest moving detection within 1 m (NaN if none)]`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub trace_speed: Vec<[f64; 3]>,
}

/// Uniform random start on `line` (a closed loop): `(s, [x, y, yaw])`.
pub fn random_start(line: &[Wpnt], rng: &mut ChaCha8Rng) -> (f64, [f64; 3]) {
    let total = line[line.len() - 1].s_m;
    let s = rng.gen_range(0.0..total);
    pose_at(line, s)
}

/// Linear interpolation of position on a closed loop; heading of the segment.
pub fn pose_at(line: &[Wpnt], s: f64) -> (f64, [f64; 3]) {
    let total = line[line.len() - 1].s_m;
    let s = s.rem_euclid(total);
    let i = line
        .partition_point(|w| w.s_m <= s)
        .clamp(1, line.len() - 1)
        - 1;
    let (a, b) = (line[i], line[i + 1]);
    let t = if b.s_m > a.s_m {
        (s - a.s_m) / (b.s_m - a.s_m)
    } else {
        0.0
    };
    let yaw = (b.y_m - a.y_m).atan2(b.x_m - a.x_m);
    (
        s,
        [
            a.x_m + t * (b.x_m - a.x_m),
            a.y_m + t * (b.y_m - a.y_m),
            yaw,
        ],
    )
}

/// Renders oriented boxes `[x, y, yaw]` of `length` x `width` into a copy of the map.
pub fn map_with_boxes(
    map: &GridMap,
    boxes: &[[f64; 3]],
    length: f64,
    width: f64,
) -> Option<GridMap> {
    let mut grey: Vec<u8> = map.free.iter().map(|&f| if f { 255 } else { 0 }).collect();
    let r = map.resolution;
    for b in boxes {
        let (s, c) = b[2].sin_cos();
        let reach = 0.5 * length.hypot(width) + r;
        let mut y = b[1] - reach;
        while y <= b[1] + reach {
            let mut x = b[0] - reach;
            while x <= b[0] + reach {
                let (dx, dy) = (x - b[0], y - b[1]);
                let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
                if lx.abs() <= length / 2.0 && ly.abs() <= width / 2.0 {
                    if let Some((row, col)) = map.world_to_cell(x, y) {
                        grey[row * map.width + col] = 0;
                    }
                }
                x += r / 2.0;
            }
            y += r / 2.0;
        }
    }
    GridMap::from_grey(
        &grey,
        map.width,
        map.height,
        r,
        map.origin_x,
        map.origin_y,
        map.origin_theta,
    )
    .ok()
}

/// Places `count` boxes on the reference line, at least 8 m ahead of the start and 8 m
/// apart, only where the wider side leaves at least 0.7 m for the car.
fn place_obstacles(
    track: &Track,
    start_s: f64,
    count: usize,
    width: f64,
    rng: &mut ChaCha8Rng,
) -> Vec<[f64; 3]> {
    let line = &track.refline.wpnts;
    let len = track.refline.length;
    let s_ref0 = track
        .refline
        .conv
        .get_frenet(
            pose_at(&track.start_line, start_s).1[0],
            pose_at(&track.start_line, start_s).1[1],
        )
        .0;
    let mut placed: Vec<(f64, [f64; 3])> = Vec::new();
    let mut tries = 0;
    while placed.len() < count && tries < 1000 {
        tries += 1;
        let off = rng.gen_range(8.0..(len - 4.0).max(8.5));
        let s = (s_ref0 + off).rem_euclid(len);
        if placed.iter().any(|(o, _)| {
            let d = (o - s).rem_euclid(len);
            d.min(len - d) < 8.0
        }) {
            continue;
        }
        let i = line
            .partition_point(|w| w.s_m <= s)
            .clamp(1, line.len() - 1)
            - 1;
        let w = line[i];
        if w.d_left.max(w.d_right) - width / 2.0 < 0.7 {
            continue;
        }
        placed.push((s, pose_at(line, s).1));
    }
    placed.into_iter().map(|(_, p)| p).collect()
}

struct Lap {
    progress: f64,
    prev_s: f64,
    last_lap_t: f64,
    laps: Vec<f64>,
}

impl Lap {
    fn new(s0: f64) -> Self {
        Self {
            progress: 0.0,
            prev_s: s0,
            last_lap_t: 0.0,
            laps: Vec::new(),
        }
    }

    fn update(&mut self, s: f64, len: f64, t: f64) {
        let mut ds = s - self.prev_s;
        if ds < -len / 2.0 {
            ds += len;
        } else if ds > len / 2.0 {
            ds -= len;
        }
        self.progress += ds;
        self.prev_s = s;
        if self.progress >= len * (self.laps.len() + 1) as f64 {
            self.laps.push(t - self.last_lap_t);
            self.last_lap_t = t;
        }
    }
}

/// Detection quality against ground truth, accumulated over the ego's control ticks.
///
/// At each tick, every truth object within `gate_far` of the ego and in front of it
/// (positive projection on its heading) is a target, and every detection in the same
/// region is a candidate. Objects behind are excluded because the stack's tracker drops
/// them by design. Targets and candidates are matched greedily
/// by distance up to `match_radius`. A target within `gate_near` counts towards
/// `recall_near`. An id switch is a target matched to a different detection id than at
/// its previous match.
#[derive(Debug, Clone, Default, Serialize)]
pub struct DetectionStats {
    pub detector: String,
    pub ticks: usize,
    pub tp: usize,
    pub fp: usize,
    pub fn_far: usize,
    pub tp_near: usize,
    pub fn_near: usize,
    pub precision: Option<f64>,
    pub recall_far: Option<f64>,
    pub recall_near: Option<f64>,
    pub rmse_s_m: Option<f64>,
    pub rmse_d_m: Option<f64>,
    pub rmse_vs_mps: Option<f64>,
    pub id_switches: usize,
    pub fp_per_tick: f64,
    pub gate_near_m: f64,
    pub gate_far_m: f64,
    pub match_radius_m: f64,
    #[serde(skip)]
    sq_s: f64,
    #[serde(skip)]
    sq_d: f64,
    #[serde(skip)]
    sq_vs: f64,
    #[serde(skip)]
    last_id: std::collections::BTreeMap<i32, i32>,
}

impl DetectionStats {
    fn new(detector: &str) -> Self {
        Self {
            detector: detector.to_string(),
            gate_near_m: 5.0,
            gate_far_m: 10.0,
            match_radius_m: 1.0,
            ..Default::default()
        }
    }

    fn tick(
        &mut self,
        ego: [f64; 3],
        truth: &[TruthObject],
        dets: &[Obstacle],
        conv: &FrenetConverter,
        len: f64,
    ) {
        self.ticks += 1;
        let (sy, cy) = ego[2].sin_cos();
        let near = |x: f64, y: f64, g: f64| {
            let (dx, dy) = (x - ego[0], y - ego[1]);
            dx.hypot(dy) <= g && dx * cy + dy * sy > 0.0
        };
        let targets: Vec<&TruthObject> = truth
            .iter()
            .filter(|t| near(t.x, t.y, self.gate_far_m))
            .collect();
        let cands: Vec<&Obstacle> = dets
            .iter()
            .filter(|d| near(d.x_m, d.y_m, self.gate_far_m))
            .collect();
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (i, t) in targets.iter().enumerate() {
            for (j, d) in cands.iter().enumerate() {
                let dist = (t.x - d.x_m).hypot(t.y - d.y_m);
                if dist <= self.match_radius_m {
                    pairs.push((dist, i, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (mut ti, mut dj) = (vec![false; targets.len()], vec![false; cands.len()]);
        for (_, i, j) in pairs {
            if ti[i] || dj[j] {
                continue;
            }
            ti[i] = true;
            dj[j] = true;
            let (t, d) = (targets[i], cands[j]);
            self.tp += 1;
            if near(t.x, t.y, self.gate_near_m) {
                self.tp_near += 1;
            }
            let (ts, td) = conv.get_frenet(t.x, t.y);
            let mut es = d.s_center - ts;
            es -= len * (es / len).round();
            self.sq_s += es * es;
            self.sq_d += (d.d_center - td).powi(2);
            let (tx, ty) = conv.derivative(ts);
            let tv = t.v * (t.yaw - ty.atan2(tx)).cos();
            self.sq_vs += (d.vs - tv).powi(2);
            if let Some(prev) = self.last_id.insert(t.id, d.id) {
                if prev != d.id {
                    self.id_switches += 1;
                }
            }
        }
        for (i, t) in targets.iter().enumerate() {
            if !ti[i] {
                self.fn_far += 1;
                if near(t.x, t.y, self.gate_near_m) {
                    self.fn_near += 1;
                }
            }
        }
        self.fp += dj.iter().filter(|m| !**m).count();
    }

    fn finish(&mut self) {
        let r = |a: usize, b: usize| (a + b > 0).then(|| a as f64 / (a + b) as f64);
        self.precision = r(self.tp, self.fp);
        self.recall_far = r(self.tp, self.fn_far);
        self.recall_near = r(self.tp_near, self.fn_near);
        if self.tp > 0 {
            let n = self.tp as f64;
            self.rmse_s_m = Some((self.sq_s / n).sqrt());
            self.rmse_d_m = Some((self.sq_d / n).sqrt());
            self.rmse_vs_mps = Some((self.sq_vs / n).sqrt());
        }
        self.fp_per_tick = self.fp as f64 / self.ticks.max(1) as f64;
    }
}

/// Outcome of a two-car race (head-to-head or slow opponent), from the ego's side.
#[derive(Debug, Clone, Default, Serialize)]
pub struct RaceStats {
    pub rival: String,
    pub ego_started_ahead: bool,
    pub start_gap_m: f64,
    /// 1 or 2: finished first (by time), else further along when the race ended.
    pub final_position: u8,
    pub overtakes_made: u32,
    pub overtakes_suffered: u32,
    /// Car-car contact: `caused` when the ego was behind (rear contact), `suffered` when
    /// ahead, `side` when within 0.3 m of level.
    pub contact: Option<&'static str>,
    pub rival_completed: bool,
    pub rival_crash: Option<&'static str>,
    pub rival_lap_times_s: Vec<f64>,
    pub rival_progress_m: f64,
    /// Seconds from the first time the ego was within 3 m behind the rival to its first
    /// pass, if it passed.
    pub time_to_overtake_s: Option<f64>,
    /// Racecraft details of every pass the ego made.
    pub passes: Vec<PassInfo>,
}

/// One pass by the ego (docs/next/RESULTS.md, racecraft metrics).
///
/// - `gap_*`: along-track centre distance behind the rival while following, within 8 m,
///   over the 5 s before the pass.
/// - `location`: `straight`, or `entry` / `apex` / `exit` of a corner. A corner is a
///   stretch where the reference line's `|κ| ≥ 0.1 1/m`; the apex is its curvature peak,
///   ±1 m.
/// - `side`: `inside` if the ego was on the corner's inner side of the rival.
/// - `braking_delta_m`: (entry/apex only) where the ego started braking for that corner,
///   relative to where the reference speed profile starts braking (positive = later).
/// - `min_lateral_sep_m`: smallest |d_ego − d_rival| while the cars overlapped along
///   track (centre distance < one car length).
#[derive(Debug, Clone, Default, Serialize)]
pub struct PassInfo {
    pub t: f64,
    pub s: f64,
    pub gap_median_m: Option<f64>,
    pub gap_min_m: Option<f64>,
    pub location: &'static str,
    pub side: &'static str,
    pub braking_delta_m: Option<f64>,
    pub min_lateral_sep_m: Option<f64>,
}

/// Ego/rival history sample: `(t, s_ego, v_ego, d_ego, d_rival, rel)`.
type Hist = (f64, f64, f64, f64, f64, f64);

fn pass_info(
    line: &[Wpnt],
    len: f64,
    hist: &std::collections::VecDeque<Hist>,
    t: f64,
    car_len: f64,
) -> PassInfo {
    let wrap = |d: f64| {
        let mut d = d.rem_euclid(len);
        if d > len / 2.0 {
            d -= len;
        }
        d
    };
    let &(_, s, _, d_e, d_o, _) = hist.back().expect("history has the current tick");
    let recent: Vec<&Hist> = hist.iter().filter(|h| h.0 >= t - 5.0).collect();
    let mut gaps: Vec<f64> = recent
        .iter()
        .filter(|h| h.5 < 0.0 && h.5 > -8.0)
        .map(|h| -h.5)
        .collect();
    gaps.sort_by(f64::total_cmp);
    let seps = recent
        .iter()
        .filter(|h| h.5.abs() < car_len)
        .map(|h| (h.3 - h.4).abs())
        .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.min(b))));
    let n = line.len().saturating_sub(1).max(1);
    let idx =
        |s: f64| ((line.partition_point(|w| w.s_m <= s.rem_euclid(len))).max(1) - 1).min(n - 1);
    let k_at = |i: usize| line[i % n].kappa_radpm;
    let i0 = idx(s);
    let mut info = PassInfo {
        t,
        s,
        gap_median_m: gaps.get(gaps.len() / 2).copied(),
        gap_min_m: gaps.first().copied(),
        location: "straight",
        side: "n/a",
        braking_delta_m: None,
        min_lateral_sep_m: seps,
    };
    if k_at(i0).abs() < 0.1 {
        return info;
    }
    // The corner around i0 and its apex.
    let (mut a, mut b) = (i0, i0);
    while k_at(a + n - 1).abs() >= 0.1 && (i0 + n - a) % n < n / 2 {
        a = (a + n - 1) % n;
    }
    while k_at(b + 1).abs() >= 0.1 && (b + n - i0) % n < n / 2 {
        b = (b + 1) % n;
    }
    let mut apex = a;
    let mut j = a;
    while j != (b + 1) % n {
        if k_at(j).abs() > k_at(apex).abs() {
            apex = j;
        }
        j = (j + 1) % n;
    }
    let s_apex = line[apex].s_m;
    let rel = wrap(s - s_apex);
    info.location = if rel.abs() <= 1.0 {
        "apex"
    } else if rel < 0.0 {
        "entry"
    } else {
        "exit"
    };
    info.side = if (d_e - d_o) * k_at(apex).signum() > 0.0 {
        "inside"
    } else {
        "outside"
    };
    if info.location != "exit" {
        // Reference braking point: walk back from the apex while the profile speed rises.
        let mut i = apex;
        let mut back = 0.0;
        while back < 30.0 && line[(i + n - 1) % n].vx_mps >= line[i].vx_mps - 1e-6 {
            back += (line[i].s_m - line[(i + n - 1) % n].s_m).rem_euclid(len);
            i = (i + n - 1) % n;
        }
        let s_b_ref = line[i].s_m;
        // Ego braking point: its speed peak on the approach (from 10 m before the
        // reference braking point to the apex).
        let approach: Vec<&Hist> = hist
            .iter()
            .filter(|h| h.0 >= t - 6.0)
            .filter(|h| {
                let r = wrap(h.1 - s_b_ref);
                r > -10.0 && wrap(h.1 - s_apex) <= 0.0
            })
            .collect();
        if let Some(pk) = approach.iter().max_by(|x, y| x.2.total_cmp(&y.2)) {
            info.braking_delta_m = Some(wrap(pk.1 - s_b_ref));
        }
    }
    info
}

/// One car in the sim.
struct Car {
    driver: Driver,
    scan: LaserScan,
    lap: Lap,
    crash: Option<Crash>,
    /// Along-track offset at the start (the leader's head start), for ordering.
    offset: f64,
    finished_t: Option<f64>,
}

impl Car {
    fn running(&self) -> bool {
        self.crash.is_none()
    }
}

fn truth_for(
    sim: &Simulator,
    me: usize,
    boxes: &[[f64; 3]],
    box_len: f64,
    box_w: f64,
) -> Vec<TruthObject> {
    let p = &sim.cfg.params;
    let mut out: Vec<TruthObject> = sim
        .agents
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != me)
        .map(|(i, a)| TruthObject {
            id: 1000 + i as i32,
            x: a.state[0],
            y: a.state[1],
            yaw: a.state[4],
            v: a.state[3],
            length: p.length,
            width: p.width,
            is_static: false,
        })
        .collect();
    out.extend(boxes.iter().enumerate().map(|(k, b)| TruthObject {
        id: 2000 + k as i32,
        x: b[0],
        y: b[1],
        yaw: b[2],
        v: 0.0,
        length: box_len,
        width: box_w,
        is_static: true,
    }));
    out
}

/// Runs one (driver, scenario, track, seed) episode.
pub fn run_episode(
    cfg: &BenchConfig,
    spec: &DriverSpec,
    label: &str,
    scenario: Scenario,
    track: &Track,
    seed: u64,
) -> Result<RunRecord, String> {
    run_episode_vs(cfg, spec, label, scenario, track, seed, None)
}

/// [`run_episode`] with a rival driver for [`Scenario::HeadToHead`].
pub fn run_episode_vs(
    cfg: &BenchConfig,
    spec: &DriverSpec,
    label: &str,
    scenario: Scenario,
    track: &Track,
    seed: u64,
    rival: Option<(&str, &DriverSpec)>,
) -> Result<RunRecord, String> {
    let wall0 = Instant::now();
    let (ego_driver, params) = (cfg.builder)(spec).map_err(|e| e.to_string())?;
    let mut rng = ChaCha8Rng::seed_from_u64(seed.wrapping_mul(0x2545_F491_4F6C_DD1D) ^ 0xB5);
    let (mut start_s, mut start_pose) = random_start(&track.start_line, &mut rng);
    if let Some(s0) = cfg.fixed_start_s {
        let len = track.start_line.last().map_or(1.0, |w| w.s_m).max(1e-6);
        start_s = s0.rem_euclid(len);
        start_pose = pose_at(&track.start_line, start_s).1;
    }

    let mut map: Arc<GridMap> = track.map.clone();
    let mut obstacles = Vec::new();
    let (mut box_len, mut box_w) = (0.0, 0.0);
    let mut second: Option<(Driver, [f64; 3], String)> = None;
    let mut ego_offset = 0.0;
    let mut rival_offset = 0.0;
    match scenario {
        Scenario::TimeTrial => {}
        Scenario::StaticObstacles {
            count,
            length,
            width,
        } => {
            obstacles = place_obstacles(track, start_s, count, width, &mut rng);
            (box_len, box_w) = (length, width);
            map = Arc::new(
                map_with_boxes(&track.map, &obstacles, length, width)
                    .ok_or("obstacle rendering produced an invalid map")?,
            );
        }
        Scenario::SlowOpponent { k, gap } => {
            let mut spec = cfg.opponent.clone();
            if let Value::Object(m) = &mut spec.params {
                m.insert("plan_speed_scale".into(), json!(k));
            } else {
                spec.params = json!({ "plan_speed_scale": k });
            }
            let (d, _) = (cfg.builder)(&spec).map_err(|e| e.to_string())?;
            let s_ref = track
                .refline
                .conv
                .get_frenet(start_pose[0], start_pose[1])
                .0;
            second = Some((
                d,
                pose_at(&track.refline.wpnts, s_ref + gap).1,
                format!("pp@k{k}"),
            ));
            rival_offset = gap;
        }
        Scenario::HeadToHead { gap, ego_ahead } => {
            let (rl, rspec) = rival.ok_or("head-to-head needs a rival driver")?;
            let (d, _) = (cfg.builder)(rspec).map_err(|e| e.to_string())?;
            // Both on the raceline, the leader `gap` metres ahead of the follower.
            let line = &track.refline.wpnts;
            let s_back = rng.gen_range(0.0..track.refline.length);
            let (back, front) = (pose_at(line, s_back), pose_at(line, s_back + gap));
            let (ego_p, riv_p) = if ego_ahead {
                (front, back)
            } else {
                (back, front)
            };
            start_s = ego_p.0;
            start_pose = ego_p.1;
            if ego_ahead {
                ego_offset = gap;
            } else {
                rival_offset = gap;
            }
            second = Some((d, riv_p.1, rl.to_string()));
        }
        Scenario::Grid {
            gap,
            lateral,
            ego_ahead,
            clamp,
        } => {
            let sim_params_half_w = cfg.sim.params.width / 2.0;
            let (rl, rspec) = rival.ok_or("a grid start needs a rival driver")?;
            let (d, _) = (cfg.builder)(rspec).map_err(|e| e.to_string())?;
            let line = &track.refline.wpnts;
            let s_back = rng.gen_range(0.0..track.refline.length);
            let off = |p: (f64, [f64; 3]), dl: f64| {
                let (sn, cs) = p.1[2].sin_cos();
                (p.0, [p.1[0] - dl * sn, p.1[1] + dl * cs, p.1[2]])
            };
            // The lateral offset is clamped to the track width there (minus half the car
            // and 0.1 m), so a narrow track does not spawn a car in the wall.
            let room = |s: f64, left: bool| {
                let s = s.rem_euclid(track.refline.length);
                let i = line
                    .partition_point(|w| w.s_m <= s)
                    .clamp(1, line.len() - 1)
                    - 1;
                let w = if left {
                    line[i].d_left
                } else {
                    line[i].d_right
                };
                (w - sim_params_half_w - 0.1).max(0.0)
            };
            let (lat_b, lat_f) = if clamp {
                (
                    lateral.min(room(s_back, false)),
                    lateral.min(room(s_back + gap, true)),
                )
            } else {
                (lateral, lateral)
            };
            let back = off(pose_at(line, s_back), -lat_b);
            let front = off(pose_at(line, s_back + gap), lat_f);
            let (ego_p, riv_p) = if ego_ahead {
                (front, back)
            } else {
                (back, front)
            };
            start_s = ego_p.0;
            start_pose = ego_p.1;
            if ego_ahead {
                ego_offset = gap;
            } else {
                rival_offset = gap;
            }
            second = Some((d, riv_p.1, rl.to_string()));
        }
        Scenario::Defender {
            k,
            gap,
            trigger,
            cover,
            version,
        } => {
            let spec = DriverSpec {
                name: "defend".into(),
                params: json!({"plan_speed_scale": k, "trigger_m": trigger, "cover_m": cover, "version": version}),
            };
            let (d, _) = (cfg.builder)(&spec).map_err(|e| e.to_string())?;
            let s_ref = track
                .refline
                .conv
                .get_frenet(start_pose[0], start_pose[1])
                .0;
            second = Some((
                d,
                pose_at(&track.refline.wpnts, s_ref + gap).1,
                format!("defend{version}@k{k}"),
            ));
            rival_offset = gap;
        }
    }
    let race = matches!(
        scenario,
        Scenario::HeadToHead { .. } | Scenario::Grid { .. }
    );

    let mut sim_cfg = cfg.sim.clone();
    if cfg.rcs.steer_rate_scale > 0.0 {
        sim_cfg.params.sv_max *= cfg.rcs.steer_rate_scale;
        sim_cfg.params.sv_min *= cfg.rcs.steer_rate_scale;
    }
    sim_cfg.num_agents = if second.is_some() { 2 } else { 1 };
    sim_cfg.seed = cfg.sim.seed.wrapping_add(seed.wrapping_mul(1000));
    let mut sim = Simulator::new(sim_cfg.clone(), map);
    let mut poses = vec![start_pose];
    if let Some((_, p, _)) = &second {
        poses.push(*p);
    }
    sim.reset(&poses);

    let ctrl_dt = 1.0 / cfg.ctrl_hz;
    let ctrl_every = ((ctrl_dt / sim_cfg.time_step).round() as usize).max(1);
    let ctrl_dt = ctrl_every as f64 * sim_cfg.time_step;
    let ctx = SlotCtx {
        vehicle: cfg.driver_vehicle.as_ref().unwrap_or(&sim_cfg.params),
        refline: &track.refline,
        track_name: &track.name,
        dt: ctrl_dt,
        seed,
        laser_x: SIM_LASER_X,
        prior_map: Some(&track.map),
        track_dir: track.stack_dir.as_deref(),
    };
    let len = track.refline.length;
    let mut cars: Vec<Car> = Vec::new();
    let mut push_car = |mut d: Driver, pose: [f64; 3], offset: f64, seed_x: u64| {
        d.reset(&SlotCtx {
            seed: seed ^ seed_x,
            ..ctx
        });
        let s0 = track.refline.conv.get_frenet(pose[0], pose[1]).0;
        cars.push(Car {
            driver: d,
            scan: laser_scan_for(&sim_cfg),
            lap: Lap::new(s0),
            crash: None,
            offset,
            finished_t: None,
        });
    };
    push_car(ego_driver, start_pose, ego_offset, 0);
    let rival_label = second.as_ref().map(|s| s.2.clone());
    if let Some((d, p, _)) = second {
        push_car(d, p, rival_offset, 0xABCD);
    }
    let setup_error = cars[0].driver.diagnostics().error;
    let mut pw = cfg.pitwall_dir.as_ref().map(|_| {
        let mut names = vec!["ego".to_string()];
        if let Some(r) = &rival_label {
            names.push(if race { "rival".into() } else { "opp".into() });
            let _ = r;
        }
        crate::pitwall::Recorder::new(
            &format!("{label} · {} · {} · seed {seed}", scenario.id(), track.name),
            json!({"driver": label, "scenario": scenario, "track": track.name, "seed": seed,
                   "rival": rival_label, "driver_params": params}),
            track,
            names,
            &obstacles,
            (box_len, box_w),
        )
    });
    let mut ctrl_tick = 0usize;

    let target = len * cfg.laps as f64;
    let max_offset = ego_offset.max(rival_offset);
    let timeout = (cfg.timeout_factor * cfg.laps as f64 * track.est_lap_time)
        .max(target / cfg.timeout_min_speed);
    let steps = (timeout / sim_cfg.time_step).ceil() as usize;
    let mut cmds = vec![[0.0, 0.0]; cars.len()];
    let mut delay_q: std::collections::VecDeque<Vec<[f64; 2]>> = std::collections::VecDeque::new();
    // Jittered delay: (release step, commands), and the commands currently applied.
    let mut jitter_q: std::collections::VecDeque<(usize, Vec<[f64; 2]>)> =
        std::collections::VecDeque::new();
    let mut applied_now = vec![[0.0, 0.0]; cars.len()];
    let mut jitter_rng = ChaCha8Rng::seed_from_u64(seed ^ 0x717e_7e17);
    // Past scans per car (most recent last) for the scan skew.
    let mut scan_hist: Vec<std::collections::VecDeque<Vec<f64>>> =
        vec![std::collections::VecDeque::new(); cars.len()];
    // Real-car stress state (ego only).
    let mut rcs_rng = ChaCha8Rng::seed_from_u64(seed ^ 0x5c5c_5c5c);
    let mut pose_hist: std::collections::VecDeque<[f64; 7]> = std::collections::VecDeque::new();
    let mut jump_off = [0.0f64; 2];
    let mut pose_n = [0.0f64; 3];
    let mut speed_applied = 0.0f64;
    let mut last_scan_t = f64::NEG_INFINITY;
    let mut held_scan: Option<(Vec<f64>, f64)> = None;
    // Observation noise: only what the drivers read; the sim's own scan (and its TTC
    // collision check) keeps `sim.scan_noise_std`.
    let obs_noise = (cfg.obs_noise_std > 0.0)
        .then(|| rand_distr::Normal::new(0.0, cfg.obs_noise_std).ok())
        .flatten();
    let mut obs_rng = ChaCha8Rng::seed_from_u64(seed ^ 0x0b5e_0b5e);

    let (mut lat_sq, mut lat_max, mut n_lat) = (0.0, 0.0f64, 0usize);
    let (mut rate_sq, mut n_rate, mut n_sat) = (0.0, 0usize, 0usize);
    let mut prev_steer: Option<f64> = None;
    let mut tick_ns = Vec::with_capacity(steps / ctrl_every + 1);
    let s_max = sim_cfg.params.s_max;
    let mut trace = Vec::new();
    let mut trace_detail = Vec::new();
    let mut trace_speed = Vec::new();
    let mut det = cars[0].driver.detector_name().map(DetectionStats::new);
    let mut stats = rival_label.as_ref().map(|r| RaceStats {
        rival: r.clone(),
        ego_started_ahead: ego_offset > rival_offset,
        start_gap_m: (ego_offset - rival_offset).abs(),
        ..Default::default()
    });
    let mut order: Option<bool> = None; // ego ahead?
    let mut close_since: Option<f64> = None;
    let mut driver_stats: Option<Value> = None;
    let mut hist: std::collections::VecDeque<Hist> = std::collections::VecDeque::new();
    let mut cur_sd = [(0.0, 0.0, 0.0); 2];
    let mut t = 0.0;

    'outer: for k in 0..steps {
        t = k as f64 * sim_cfg.time_step;
        if k % ctrl_every == 0 {
            ctrl_tick += 1;
            for i in 0..cars.len() {
                let st = sim.agents[i].state;
                let (s, d) = track.refline.conv.get_frenet(st[0], st[1]);
                if i < 2 {
                    cur_sd[i] = (s, d, st[3]);
                }
                let car = &mut cars[i];
                if k > 0 && car.running() {
                    car.lap.update(s, len, t);
                    if let Some(p) = pw.as_mut() {
                        p.laps(i, t, &car.lap.laps);
                    }
                    // Head-to-head: one finish line for both cars, the leader's start
                    // crossed for the `laps`-th time. Otherwise the car's own laps.
                    let done = if race {
                        car.lap.progress + car.offset >= target + max_offset
                    } else {
                        car.lap.laps.len() >= cfg.laps
                    };
                    if car.finished_t.is_none() && done {
                        car.finished_t = Some(t);
                    }
                }
                if i == 0 && car.running() {
                    if car.finished_t.is_some() && !race {
                        break 'outer;
                    }
                    lat_sq += d * d;
                    lat_max = lat_max.max(d.abs());
                    n_lat += 1;
                }
                if !car.running() {
                    cmds[i] = [0.0, 0.0];
                    continue;
                }
                if cfg.scan_skew_steps > 0 && scan_hist[i].len() > cfg.scan_skew_steps {
                    let old = &scan_hist[i][scan_hist[i].len() - 1 - cfg.scan_skew_steps];
                    car.scan.ranges.copy_from_slice(old);
                } else {
                    car.scan.ranges.copy_from_slice(&sim.observation().scans[i]);
                }
                if let Some(nd) = &obs_noise {
                    for r in car.scan.ranges.iter_mut() {
                        *r += nd.sample(&mut obs_rng);
                    }
                }
                let rc = &cfg.rcs;
                if i == 0 && (rc.dropout > 0.0 || rc.false_returns > 0.0) {
                    let rmax = car.scan.range_max;
                    for r in car.scan.ranges.iter_mut() {
                        let u: f64 = rcs_rng.gen();
                        if u < rc.dropout {
                            *r = rmax;
                        } else if u < rc.dropout + rc.false_returns {
                            *r = rcs_rng.gen_range(0.3..(*r).max(0.4));
                        }
                    }
                }
                car.scan.stamp =
                    if cfg.scan_skew_steps > 0 && scan_hist[i].len() > cfg.scan_skew_steps {
                        t - cfg.scan_skew_steps as f64 * sim_cfg.time_step
                    } else {
                        t
                    };
                // Scan rate (ego): hold the last scan between updates.
                if i == 0 && cfg.rcs.scan_hz > 0.0 {
                    if t - last_scan_t >= 1.0 / cfg.rcs.scan_hz - 1e-9 || held_scan.is_none() {
                        last_scan_t = t;
                        held_scan = Some((car.scan.ranges.clone(), car.scan.stamp));
                    } else if let Some((r, st0)) = &held_scan {
                        car.scan.ranges.copy_from_slice(r);
                        car.scan.stamp = *st0;
                    }
                }
                // Localization (ego): lag, white noise and decaying jumps on the pose.
                let odom: Odom = if i == 0 {
                    let rc = &cfg.rcs;
                    pose_hist.push_back(st);
                    while pose_hist.len() > rc.pose_lag_steps / ctrl_every.max(1) + 1 {
                        pose_hist.pop_front();
                    }
                    let lagged = *pose_hist.front().expect("pushed");
                    let mut o = odom_from_state(&lagged, t);
                    if rc.jump_rate_hz > 0.0 && rcs_rng.gen::<f64>() < rc.jump_rate_hz * ctrl_dt {
                        let a: f64 = rcs_rng.gen_range(0.0..std::f64::consts::TAU);
                        let m = rc.jump_m * rcs_rng.gen_range(0.5..1.0);
                        jump_off = [jump_off[0] + m * a.cos(), jump_off[1] + m * a.sin()];
                    }
                    let decay = (-ctrl_dt / 1.0).exp();
                    jump_off = [jump_off[0] * decay, jump_off[1] * decay];
                    if rc.pose_noise_m > 0.0 || rc.yaw_noise_rad > 0.0 {
                        let n = rand_distr::Normal::new(0.0, 1.0).expect("unit normal");
                        let a = if rc.pose_tau_s > 0.0 {
                            (-ctrl_dt / rc.pose_tau_s).exp()
                        } else {
                            0.0
                        };
                        let b = (1.0 - a * a).sqrt();
                        for (k, sd) in [rc.pose_noise_m, rc.pose_noise_m, rc.yaw_noise_rad]
                            .into_iter()
                            .enumerate()
                        {
                            pose_n[k] = a * pose_n[k] + b * sd * n.sample(&mut rcs_rng);
                        }
                        o.x += pose_n[0];
                        o.y += pose_n[1];
                        o.yaw += pose_n[2];
                    }
                    o.x += jump_off[0];
                    o.y += jump_off[1];
                    if rc.vy_zero {
                        o.vy = 0.0;
                    }
                    for k in [rc.odom_vscale, rc.vesc_scale] {
                        if k > 0.0 {
                            o.vx *= k;
                            o.vy *= k;
                        }
                    }
                    if rc.vy_noise > 0.0 {
                        let n = rand_distr::Normal::new(0.0, rc.vy_noise).expect("vy noise");
                        o.vy += n.sample(&mut rcs_rng);
                    }
                    o.vy +=
                        rc.vy_bias * o.yaw_rate.signum() * (o.yaw_rate.abs() > 0.2) as i32 as f64;
                    o
                } else {
                    odom_from_state(&st, t)
                };
                let truth = truth_for(&sim, i, &obstacles, box_len, box_w);
                let obs = Obs {
                    stamp: t,
                    odom: &odom,
                    frenet: Some(FrenetState {
                        s,
                        d,
                        vs: odom.vx,
                        vd: odom.vy,
                    }),
                    scan: &car.scan,
                    refline: &track.refline,
                    obstacles: &[],
                    steer: st[2],
                    truth: &truth,
                };
                let c0 = Instant::now();
                let c = car.driver.act(&obs);
                if i == 0 {
                    tick_ns.push(c0.elapsed().as_nanos() as u64);
                    if let Some(p) = prev_steer {
                        let r = (c.steering_angle - p) / ctrl_dt;
                        rate_sq += r * r;
                        n_rate += 1;
                    }
                    prev_steer = Some(c.steering_angle);
                    if cfg.record_trace {
                        trace.push([t, st[0], st[1], st[3], st[2], c.steering_angle, c.speed, d]);
                        let state = car
                            .driver
                            .plan()
                            .and_then(|p| p.behaviour.as_ref())
                            .map_or(String::new(), |b| b.state.clone());
                        let dets = car
                            .driver
                            .detections()
                            .iter()
                            .map(|o| {
                                [
                                    o.id as f64,
                                    o.s_center,
                                    o.d_center,
                                    if o.is_static { 1.0 } else { 0.0 },
                                ]
                            })
                            .collect();
                        trace_detail.push((state, dets));
                        if sim.agents.len() > 1 {
                            let os = sim.agents[1].state;
                            let vs = car
                                .driver
                                .detections()
                                .iter()
                                .filter(|o| {
                                    !o.is_static && (o.x_m - os[0]).hypot(o.y_m - os[1]) < 1.0
                                })
                                .map(|o| o.vs)
                                .next()
                                .unwrap_or(f64::NAN);
                            trace_speed.push([t, os[3], vs]);
                        }
                    }
                    if c.steering_angle.abs() >= cfg.saturation_frac * s_max {
                        n_sat += 1;
                    }
                    if let Some(ds) = det.as_mut() {
                        ds.tick(
                            [st[0], st[1], st[4]],
                            &truth,
                            car.driver.detections(),
                            &track.refline.conv,
                            len,
                        );
                    }
                }
                cmds[i] = [c.steering_angle, c.speed];
                for (kind, text) in car.driver.take_events() {
                    if kind == "stats" {
                        if i == 0 {
                            driver_stats = serde_json::from_str(&text).ok();
                        }
                    } else if kind == "metrics" {
                        if let (Some(p), Ok(v)) = (
                            pw.as_mut(),
                            serde_json::from_str::<Vec<(String, f32)>>(&text),
                        ) {
                            p.metrics(i, t, v);
                        }
                    } else if let Some(p) = pw.as_mut() {
                        p.event(i, t, &kind, text);
                    }
                }
                if let Some(p) = pw.as_mut() {
                    p.car(i, t, &st, &c, &car.driver, s, d);
                    if ctrl_tick.is_multiple_of(crate::pitwall::STACK_EVERY) {
                        p.stack(i, t, &car.driver);
                    }
                }
            }
            // Ordering and overtakes (two cars, both running).
            if let (Some(rs), true) = (stats.as_mut(), cars.len() == 2) {
                if cars[0].running() && cars[1].running() {
                    let rel = (cars[0].lap.progress + cars[0].offset)
                        - (cars[1].lap.progress + cars[1].offset);
                    hist.push_back((t, cur_sd[0].0, cur_sd[0].2, cur_sd[0].1, cur_sd[1].1, rel));
                    while hist.front().is_some_and(|h| h.0 < t - 10.0) {
                        hist.pop_front();
                    }
                    if (-3.0..0.0).contains(&rel) && close_since.is_none() {
                        close_since = Some(t);
                    }
                    let now_ahead = if rel > 0.5 {
                        Some(true)
                    } else if rel < -0.5 {
                        Some(false)
                    } else {
                        None
                    };
                    if let Some(a) = now_ahead {
                        match order {
                            Some(false) if a => {
                                rs.overtakes_made += 1;
                                rs.passes.push(pass_info(
                                    &track.refline.wpnts,
                                    len,
                                    &hist,
                                    t,
                                    sim_cfg.params.length,
                                ));
                                if rs.time_to_overtake_s.is_none() {
                                    rs.time_to_overtake_s = close_since.map(|c| t - c);
                                }
                            }
                            Some(true) if !a => rs.overtakes_suffered += 1,
                            _ => {}
                        }
                        order = Some(a);
                    }
                }
            }
            if race && cars.iter().all(|c| !c.running() || c.finished_t.is_some()) {
                break;
            }
        }
        let (hits, idx): (Vec<bool>, Vec<i32>) = {
            let applied = if cfg.cmd_delay_jitter_steps > 0 {
                if k % ctrl_every == 0 {
                    // Ordered transport: a command is never released before an earlier one.
                    let extra = jitter_rng.gen_range(0..=cfg.cmd_delay_jitter_steps);
                    let rel = (k + cfg.cmd_delay_steps + extra)
                        .max(jitter_q.back().map_or(0, |b: &(usize, Vec<[f64; 2]>)| b.0));
                    jitter_q.push_back((rel, cmds.clone()));
                }
                // Release every command due by now; the latest released one applies.
                let mut keep = std::collections::VecDeque::new();
                let mut best: Option<usize> = None;
                for (rel, c) in jitter_q.drain(..) {
                    if rel <= k {
                        if best.is_none_or(|b| rel >= b) {
                            best = Some(rel);
                            applied_now = c;
                        }
                    } else {
                        keep.push_back((rel, c));
                    }
                }
                jitter_q = keep;
                applied_now.clone()
            } else if cfg.cmd_delay_steps == 0 {
                cmds.clone()
            } else {
                delay_q.push_back(cmds.clone());
                if delay_q.len() > cfg.cmd_delay_steps {
                    delay_q.pop_front().expect("non-empty")
                } else {
                    vec![[0.0, 0.0]; cmds.len()]
                }
            };
            let mut applied = applied;
            if !applied.is_empty() {
                let rc = &cfg.rcs;
                applied[0][0] += rc.steer_offset_rad;
                if rc.vesc_scale > 0.0 {
                    applied[0][1] /= rc.vesc_scale;
                }
                if rc.speed_lag_s > 0.0 {
                    let a = (sim_cfg.time_step / rc.speed_lag_s).min(1.0);
                    speed_applied += a * (applied[0][1] - speed_applied);
                    applied[0][1] = speed_applied;
                }
            }
            let ob = sim.step(&applied);
            if cfg.scan_skew_steps > 0 {
                for (i, h) in scan_hist.iter_mut().enumerate() {
                    h.push_back(ob.scans[i].clone());
                    while h.len() > cfg.scan_skew_steps + 1 {
                        h.pop_front();
                    }
                }
            }
            (ob.collisions.clone(), ob.collision_idx.clone())
        };
        let mut contact = false;
        for i in 0..cars.len() {
            if !hits[i] || !cars[i].running() {
                continue;
            }
            let st = sim.agents[i].state;
            let kind = if idx[i] >= 0 {
                contact = true;
                "car"
            } else if obstacles
                .iter()
                .any(|b| (b[0] - st[0]).hypot(b[1] - st[1]) < 0.9)
            {
                "obstacle"
            } else {
                "wall"
            };
            let (s, _) = track.refline.conv.get_frenet(st[0], st[1]);
            let car = &mut cars[i];
            car.lap.update(s, len, t);
            if let Some(p) = pw.as_mut() {
                p.event(
                    i,
                    t,
                    if kind == "car" { "contact" } else { "crash" },
                    format!("{kind} collision"),
                );
            }
            car.crash = Some(Crash {
                kind,
                t: t + sim_cfg.time_step,
                progress_frac: (car.lap.progress / target).clamp(0.0, 1.0),
            });
        }
        if contact {
            if let Some(rs) = stats.as_mut() {
                let rel = (cars[0].lap.progress + cars[0].offset)
                    - (cars[1].lap.progress + cars[1].offset);
                rs.contact = Some(if rel.abs() < 0.3 {
                    "side"
                } else if rel < 0.0 {
                    "caused"
                } else {
                    "suffered"
                });
            }
            break;
        }
        if !cars[0].running() && !race {
            break;
        }
        if race && cars.iter().all(|c| !c.running() || c.finished_t.is_some()) {
            break;
        }
    }

    if let (Some(p), Some(dir)) = (pw.as_ref(), cfg.pitwall_dir.as_ref()) {
        let f = crate::pitwall::file_for(
            dir,
            &scenario.id(),
            &track.name,
            label,
            seed,
            rival_label.as_deref(),
        );
        if let Err(e) = p.write(&f) {
            eprintln!("pitwall: cannot write {}: {e}", f.display());
        }
    }
    let ego = &cars[0];
    let completed = ego.crash.is_none() && ego.lap.laps.len() >= cfg.laps;
    let timeout = ego.crash.is_none() && !completed;
    let progress_frac = (ego.lap.progress / target).clamp(0.0, 1.0);
    let opponent_crashed = cars
        .get(1)
        .map(|c| c.crash.is_some() || sim.agents[1].in_collision);
    if let (Some(rs), Some(r)) = (stats.as_mut(), cars.get(1)) {
        rs.rival_completed = r.crash.is_none() && r.lap.laps.len() >= cfg.laps;
        rs.rival_crash = r.crash.as_ref().map(|c| c.kind);
        rs.rival_lap_times_s = r.lap.laps.clone();
        rs.rival_progress_m = r.lap.progress;
        // Head-to-head: first across the common line, else further along. Slow opponent
        // (the ego stops at its own lap count): order on track when the episode ended.
        let key = |c: &Car| {
            (
                if race {
                    c.finished_t.unwrap_or(f64::INFINITY)
                } else {
                    0.0
                },
                -(c.lap.progress + c.offset),
            )
        };
        let (a, b) = (key(ego), key(r));
        rs.final_position = if a.0 < b.0 || (a.0 == b.0 && a.1 <= b.1) {
            1
        } else {
            2
        };
    }
    if let Some(d) = det.as_mut() {
        d.finish();
    }
    let diag = ego.driver.diagnostics();
    let driver_errors = setup_error
        .or(diag.error)
        .or_else(|| (diag.failures > 0).then(|| format!("{} solver failures", diag.failures)));
    let deadline = (ctrl_dt * 1e9) as u64;
    Ok(RunRecord {
        driver: ego.driver.name(),
        driver_label: label.to_string(),
        driver_params: params,
        scenario: scenario.id(),
        scenario_params: scenario,
        track: track.name.clone(),
        track_source: track.source.clone(),
        ref_kind: track.ref_kind,
        ref_length_m: len,
        est_lap_time_s: track.est_lap_time,
        seed,
        start_s,
        completed,
        lap_times_s: ego.lap.laps.clone(),
        crash: ego.crash.clone(),
        timeout,
        sim_time_s: t,
        progress_frac,
        progress_m: ego.lap.progress,
        avg_speed_mps: if t > 0.0 {
            ego.lap.progress.max(0.0) / t
        } else {
            0.0
        },
        lat_err_rms_m: if n_lat > 0 {
            (lat_sq / n_lat as f64).sqrt()
        } else {
            0.0
        },
        lat_err_max_m: lat_max,
        steer_rate_rms_radps: if n_rate > 0 {
            (rate_sq / n_rate as f64).sqrt()
        } else {
            0.0
        },
        saturation_frac: n_sat as f64 / tick_ns.len().max(1) as f64,
        compute: Percentiles::from_ns(tick_ns, deadline),
        obstacles,
        opponent_crashed,
        driver_errors,
        detection: det,
        driver_stats,
        race: stats,
        sim_config: cfg.to_json(),
        version: env!("CARGO_PKG_VERSION"),
        git_sha: std::env::var("UNICORN_GIT_SHA").ok(),
        wall_time_s: wall0.elapsed().as_secs_f64(),
        trace,
        trace_detail,
        trace_speed,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scenario_parsing() {
        assert_eq!(Scenario::parse("tt"), Some(Scenario::TimeTrial));
        assert_eq!(Scenario::parse("opp0.5").unwrap().id(), "opp_k0.5");
        assert_eq!(Scenario::parse("opp:0.7").unwrap().id(), "opp_k0.7");
        assert_eq!(Scenario::parse("static:2").unwrap().id(), "static_obs2");
        assert!(Scenario::parse("opp-1").is_none());
        assert!(Scenario::parse("bogus").is_none());
    }

    #[test]
    fn percentiles_match_numpy_linear() {
        let p = Percentiles::from_ns((1..=100).map(|v| v * 1000).collect(), 50_000);
        assert!((p.p50_us - 50.5).abs() < 1e-9);
        assert!((p.p99_us - 99.01).abs() < 1e-9);
        assert_eq!(p.deadline_misses, 50);
    }

    #[test]
    fn pose_at_interpolates_and_wraps() {
        let line: Vec<Wpnt> = (0..=4)
            .map(|i| {
                let (x, y) = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)][i];
                Wpnt {
                    x_m: x,
                    y_m: y,
                    s_m: i as f64,
                    ..Default::default()
                }
            })
            .collect();
        let (_, p) = pose_at(&line, 0.5);
        assert!((p[0] - 0.5).abs() < 1e-12 && p[1].abs() < 1e-12 && p[2].abs() < 1e-12);
        let (s, p) = pose_at(&line, 5.5);
        assert!((s - 1.5).abs() < 1e-12 && (p[1] - 0.5).abs() < 1e-12);
    }
}
