//! Controller-on-simulator time trial. Scheduling mirrors `baseline/run_closed_loop.py`.

use serde::Serialize;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;
use unicorn_control::l1::{ControlInput, L1Controller, L1Params, LocalWaypoint, ParamError, State};
use unicorn_control::ControlError;
use unicorn_core::math::np_argmin;
use unicorn_core::spline::SplineError;
use unicorn_core::wpnt::WaypointError;
use unicorn_core::{FrenetConverter, GlobalWaypoints};
use unicorn_sim::{GridMap, MapError, Simulator, SimulatorConfig};

pub const DT: f64 = 0.0125;
pub const CTRL_DT: f64 = 0.02;
pub const SCAN_BEAMS: usize = 2160;
pub const HORIZON: usize = 80;

#[derive(Debug, thiserror::Error)]
pub enum RunError {
    #[error(transparent)]
    Map(#[from] MapError),
    #[error(transparent)]
    Waypoints(#[from] WaypointError),
    #[error(transparent)]
    Spline(#[from] SplineError),
    #[error(transparent)]
    Param(#[from] ParamError),
    #[error(transparent)]
    Control(#[from] ControlError),
    #[error("cannot read {0}: {1}")]
    Io(PathBuf, std::io::Error),
    #[error("{0} has no waypoints")]
    Empty(PathBuf),
}

#[derive(Debug, Clone)]
pub struct Options {
    /// Folder with the stack data (maps, config): `stack/` of this repository.
    pub stack_root: PathBuf,
    pub map: String,
    pub duration: f64,
    pub speed_scale: f64,
    pub noise: bool,
    /// Record a trace sample every 20 physics steps.
    pub record_trace: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Stats {
    pub mean_us: f64,
    pub p50_us: f64,
    pub p99_us: f64,
    pub max_us: f64,
}

impl Stats {
    pub(crate) fn from_ns(mut ns: Vec<u64>) -> Self {
        ns.sort_unstable();
        let n = ns.len();
        // Linear interpolation between ranks, matching np.percentile's default.
        let pct = |q: f64| {
            let r = q / 100.0 * (n - 1) as f64;
            let lo = r.floor() as usize;
            let hi = r.ceil() as usize;
            (ns[lo] as f64 + (ns[hi] as f64 - ns[lo] as f64) * (r - lo as f64)) / 1000.0
        };
        Self {
            mean_us: ns.iter().sum::<u64>() as f64 / n as f64 / 1000.0,
            p50_us: pct(50.0),
            p99_us: pct(99.0),
            max_us: ns[n - 1] as f64 / 1000.0,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Summary {
    #[serde(rename = "impl")]
    pub implementation: &'static str,
    pub map: String,
    pub duration_s: f64,
    pub steps: usize,
    pub laps: Vec<f64>,
    pub collided_at: Option<f64>,
    pub mean_abs_d: f64,
    pub max_abs_d: f64,
    pub startup_s: f64,
    pub sim_step: Stats,
    pub control_step: Stats,
    pub realtime_factor: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct TraceSample {
    pub k: usize,
    pub state: [f64; 7],
    pub cmd: [f64; 2],
}

pub fn run(opts: &Options) -> Result<(Summary, Vec<TraceSample>), RunError> {
    let t0 = Instant::now();
    let map_dir = opts.stack_root.join("stack_master/maps").join(&opts.map);
    let yaml = map_dir.join(format!("{}.yaml", opts.map));
    let map = Arc::new(GridMap::load(&yaml, Some(".png"))?);
    let wp_path = map_dir.join("global_waypoints.json");
    let global = GlobalWaypoints::load(&wp_path)?.iqp;
    if global.is_empty() {
        return Err(RunError::Empty(wp_path));
    }
    let cfg_path = opts.stack_root.join("stack_master/config/controller.yaml");
    let cfg = read_to_string(&cfg_path)?;
    let params = L1Params::from_ros_yaml(&cfg)?;

    let xs: Vec<f64> = global.iter().map(|w| w.x_m).collect();
    let ys: Vec<f64> = global.iter().map(|w| w.y_m).collect();
    let conv = FrenetConverter::new(&xs, &ys, None)?;
    let track_length = global[global.len() - 1].s_m;
    let table: Vec<LocalWaypoint> = global
        .iter()
        .map(|w| {
            let mut l = LocalWaypoint::from(w);
            l.speed *= opts.speed_scale;
            l
        })
        .collect();

    let mut ctl = L1Controller::new(params, conv.clone());
    let sim_cfg = SimulatorConfig {
        time_step: DT,
        num_beams: SCAN_BEAMS,
        scan_noise_std: if opts.noise { 0.01 } else { 0.0 },
        ..Default::default()
    };
    let mut sim = Simulator::new(sim_cfg, map);
    let start = global[0];
    sim.reset(&[[start.x_m, start.y_m, start.psi_rad]]);
    let startup_s = t0.elapsed().as_secs_f64();

    let steps = (opts.duration / DT).round() as usize;
    let mut cmd = [0.0, 0.0];
    let mut next_ctrl = 0.0;
    let mut sim_ns = Vec::with_capacity(steps);
    let mut ctl_ns = Vec::with_capacity(steps);
    let mut errors = Vec::with_capacity(steps);
    let mut trace = Vec::new();
    let mut local = vec![LocalWaypoint::default(); HORIZON];
    let (mut progress, mut prev_s, mut last_lap_t) = (0.0, 0.0, 0.0);
    let mut laps = Vec::new();
    let mut collided_at = None;

    for k in 0..steps {
        let t = k as f64 * DT;
        if t >= next_ctrl - 1e-12 {
            next_ctrl += CTRL_DT;
            let st = sim.agents[0].state;
            let yaw = st[4].sin().atan2(st[4].cos());
            let c0 = Instant::now();
            let i0 = np_argmin(
                xs.iter()
                    .zip(&ys)
                    .map(|(x, y)| (x - st[0]).hypot(y - st[1])),
            )
            .expect("waypoints checked non-empty");
            for (j, slot) in local.iter_mut().enumerate() {
                *slot = table[(i0 + j) % table.len()];
            }
            let (s, d) = conv.get_frenet(st[0], st[1]);
            let out = ctl.step(&ControlInput {
                state: State::Other,
                pose: [st[0], st[1], yaw],
                waypoints: &local,
                speed_now: st[3],
                yaw_rate: 0.0,
                opponent: None,
                frenet: [s, d, st[3], 0.0],
                acc_now: [0.0; 10],
                track_length,
            })?;
            ctl_ns.push(c0.elapsed().as_nanos() as u64);
            cmd = [out.steering_angle, out.speed];

            errors.push(d.abs());
            let mut ds = s - prev_s;
            if ds < -track_length / 2.0 {
                ds += track_length;
            } else if ds > track_length / 2.0 {
                ds -= track_length;
            }
            progress += ds;
            prev_s = s;
            if progress >= track_length * (laps.len() + 1) as f64 {
                laps.push(t - last_lap_t);
                last_lap_t = t;
            }
        }
        let s0 = Instant::now();
        let obs = sim.step(&[cmd]);
        let collided = obs.collisions[0];
        sim_ns.push(s0.elapsed().as_nanos() as u64);
        if collided && collided_at.is_none() {
            collided_at = Some(t);
        }
        if opts.record_trace && k % 20 == 0 {
            trace.push(TraceSample {
                k,
                state: sim.agents[0].state,
                cmd,
            });
        }
    }

    let total_ns: u64 = sim_ns.iter().sum::<u64>() + ctl_ns.iter().sum::<u64>();
    let summary = Summary {
        implementation: "rust",
        map: opts.map.clone(),
        duration_s: opts.duration,
        steps,
        laps,
        collided_at,
        mean_abs_d: errors.iter().sum::<f64>() / errors.len() as f64,
        max_abs_d: errors.iter().fold(0.0, |a: f64, &b| a.max(b)),
        startup_s,
        sim_step: Stats::from_ns(sim_ns),
        control_step: Stats::from_ns(ctl_ns),
        realtime_factor: opts.duration / (total_ns as f64 * 1e-9),
    };
    Ok((summary, trace))
}

fn read_to_string(path: &Path) -> Result<String, RunError> {
    std::fs::read_to_string(path).map_err(|e| RunError::Io(path.to_owned(), e))
}
