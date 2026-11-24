//! Localization runs on converted real-car logs (`scripts/real1111/convert_usds.py`) with
//! per-scan output, for the offline real-car evaluation (docs: results run.md of
//! 2026-11-14-real-localization-eval).
//!
//! Methods:
//! - `slam-loc`: unicorn-slam on the frozen map, the final configuration of RESULTS.md
//!   (stack localization config + wheel odometry in the extrapolator + rotation prior at the
//!   prediction + two-step relocalization), graph on the scan thread (synchronous).
//! - `pf`: unicorn-pf with a pf.yaml (default: the stack's), `OdomModel::Velocity`, fed the
//!   wheel odometry twist (or the gyro yaw rate with `--pf-yaw gyro`). Initial pose as
//!   `/initialpose` gives it (the stack spreads 0.5 m / 0.4 rad around it).
//! - `slam-map`: unicorn-slam SLAM without a prior map (final mapping configuration).
//!
//! Output: `<out>.csv` with one row per scan (`t,x,y,theta,ms,score,reloc`; pose of the
//! dataset's tracking frame, NaN when the method gave none) and `<out>.json` with the run
//! statistics. `t` is the time the pose refers to: the last beam for unicorn-slam (it unwarps
//! every beam to that time), the middle of the scan for the particle filter (no unwarping).

use clap::Parser;
use serde_json::json;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;
use unicorn_pf::{ChaChaPfRng, OccupancyGrid, OdomModel, ParticleFilter, PfParams, ScanInput};
use unicorn_slam::extrapolator::{ImuSample, OdometrySample};
use unicorn_slam::floor::FloorRejectOptions;
use unicorn_slam::graph::pose_graph::PoseGraphOptions;
use unicorn_slam::io::rosmap::FrozenMap;
use unicorn_slam::local::{LocalOptions, RotationPrior};
use unicorn_slam::localization::{
    Localizer, LocalizerOptions, RelocalizationOptions, SlipGateOptions,
};
use unicorn_slam::Pose2;
use unicorn_slam_bench::dataset::{interpolate, Dataset};
use unicorn_slam_bench::metrics::latency;
use unicorn_slam_bench::runner::{events, Event};

#[derive(Parser)]
#[command(about = "Localization on converted real-car logs, per-scan output")]
struct Args {
    /// slam-loc | pf | slam-map
    #[arg(long)]
    method: String,
    #[arg(long)]
    data: PathBuf,
    /// Map yaml (slam-loc, pf).
    #[arg(long)]
    map: Option<PathBuf>,
    /// Output prefix: writes <out>.csv and <out>.json.
    #[arg(long)]
    out: PathBuf,
    /// Mask the floor band: beams with bearing in [--floor-bearing-min, --floor-bearing-max]
    /// degrees and a range below --floor-range are set to NaN (dropped by every method).
    #[arg(long)]
    floor_mask: bool,
    #[arg(long, default_value_t = -45.0, allow_hyphen_values = true)]
    floor_bearing_min: f64,
    #[arg(long, default_value_t = 90.0)]
    floor_bearing_max: f64,
    #[arg(long, default_value_t = 5.0)]
    floor_range: f64,
    /// slam-loc: per-beam floor rejection in the localizer (`LocalizerOptions::floor_reject`,
    /// `FloorRejectOptions::real_car()`; 2026-11-15-floor-mask): the returns on the scan's floor
    /// line are dropped. Independent of --floor-mask (which masks the dataset before any method).
    #[arg(long)]
    floor_reject: bool,
    /// Floor rejection: relative band half-width (knob; default the real car's 0.08).
    #[arg(long)]
    floor_tol: Option<f64>,
    /// Floor rejection: prior line only, no per-scan fit (diagnostic).
    #[arg(long)]
    floor_no_fit: bool,
    /// Floor rejection: no accelerometer in the prior (static line only).
    #[arg(long)]
    floor_no_accel: bool,
    /// Floor rejection: override the measured prior `a0,b0,a_per_accel_x,b_per_accel_y` [1/m,
    /// 1/m per m/s²] (sensitivity checks).
    #[arg(long, allow_hyphen_values = true)]
    floor_prior: Option<String>,
    /// Floor rejection: write the line of every scan to `<out>.floor.csv`.
    #[arg(long)]
    floor_trace: bool,
    /// slam-*: no wheel odometry in the extrapolator.
    #[arg(long)]
    no_odom: bool,
    /// slam-*: no gyro (yaw rate from odometry or poses).
    #[arg(long)]
    no_imu: bool,
    /// slam-loc: no relocalization.
    #[arg(long)]
    no_reloc: bool,
    /// slam-loc: measured odometry-scale uncertainty (1σ; PARAMS.md, sim value 0.017).
    #[arg(long, default_value_t = 0.017)]
    odom_scale_sigma: f64,
    /// pf: parameter file (particle_filter.ros__parameters).
    #[arg(
        long,
        default_value = "../unicorn-racing-stack/stack_master/config/pf.yaml"
    )]
    pf_yaml: PathBuf,
    /// pf: yaw-rate source, `odom` (the stack: /vesc/odom twist) or `gyro`.
    #[arg(long, default_value = "odom")]
    pf_yaw: String,
    /// pf: comma-separated fix_pf_* flags to switch on (skip_nan is always on, see below).
    #[arg(long, default_value = "")]
    pf_fix: String,
    #[arg(long, default_value_t = 1)]
    pf_seed: u64,
    #[arg(long, default_value_t = 1)]
    pf_threads: usize,
    /// slam-map: also write the built map as <out>.pgm/.yaml.
    #[arg(long)]
    write_map: bool,
    /// Replace the dataset's wheel odometry by this CSV (`t,x,y,yaw,v,w`, dataset time;
    /// scripts/real1111/make_odom.py), e.g. odometry recomputed with other VESC gains.
    #[arg(long)]
    odom_csv: Option<PathBuf>,
    /// slam-loc: only the forward wheel displacement, heading from the gyro
    /// (`LocalizerOptions::odom_speed_only`).
    #[arg(long)]
    odom_speed_only: bool,
    /// slam-loc: wheel-slip gate (`LocalizerOptions::slip_gate`) with the settings below.
    #[arg(long)]
    slip_gate: bool,
    /// Gate: wheel vs scan-matched velocity difference that closes it [m/s].
    #[arg(long, default_value_t = 0.5)]
    gate_speed: f64,
    /// Gate: friction limit of the wheel-implied acceleration [m/s²]; `tire` = μ·g of the run's
    /// tire set (sysid vehicle_params: tape 0.38, normal 1.35, slick 0.59).
    #[arg(long, default_value = "tire")]
    gate_accel: String,
    /// Gate: closed for this long after the last trigger [s].
    #[arg(long, default_value_t = 0.5)]
    gate_hold: f64,
    /// Gate: window of the scan-matched velocity and the wheel acceleration [s].
    #[arg(long, default_value_t = 0.1)]
    gate_window: f64,
    /// slam-loc: carry the velocity across relocalization restarts
    /// (`LocalizerOptions::carry_velocity`).
    #[arg(long)]
    carry_velocity: bool,
    /// slam-loc: starting velocity at the initial pose: none (standstill, the default), wheel
    /// (the odometry speed at the first scan, along the heading) or truth (from the GT).
    #[arg(long, default_value = "none")]
    init_velocity: String,
    /// slam-loc: relocalization acceptance score (`RelocalizationOptions::min_score`).
    #[arg(long)]
    reloc_min_score: Option<f32>,
    /// Added to every scan time [s] (sensitivity check: +0.02818 restores the uncorrected late
    /// Hokuyo header stamps of the real car).
    #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
    scan_time_offset: f64,
    /// slam-loc: keep Cartographer's 15 m constraint-distance gate on the ROS-map frozen map,
    /// measured from the map origin (`LocalizerOptions::ros_map_distance_gate`; the behaviour
    /// before 2026-11-15-slam-jumps).
    #[arg(long)]
    ros_map_distance_gate: bool,
    /// slam-loc kidnap test: initial pose = GT at the first scan composed with this offset
    /// `dx,dy,dtheta` (m, m, rad; in the GT pose's frame), so tracking starts wrong and only a
    /// relocalization can recover.
    #[arg(long, allow_hyphen_values = true)]
    init_offset: Option<String>,
    /// slam-loc diagnostic: write every slip-gate evaluation to `<out>.gate.csv`
    /// (`Localizer::enable_gate_trace`; the other outputs are unchanged).
    #[arg(long)]
    gate_trace: bool,
    /// Gate: a window with scans predicted while the gate was closed counts only where the scans
    /// settle the closed-state front end within the hold (`LocalizerOptions::slip_gate_settled_check`;
    /// 2026-11-15-slip-gate).
    #[arg(long)]
    gate_settled_check: bool,
    /// Replace the dataset's gyro by this CSV (`t,gyro_z`, dataset time, rad/s), e.g. another
    /// IMU of the car (Part B of 2026-11-15-slip-gate: the VESC IMU instead of the MicroStrain).
    #[arg(long)]
    imu_csv: Option<PathBuf>,
    /// slam-loc: a held far relocalization candidate is verified only by the next search
    /// (`RelocalizationOptions::hold_next_search_only`; 2026-11-15-reloc-lookalike).
    #[arg(long)]
    reloc_hold_next_search: bool,
    /// slam-loc: a held far candidate expires when its lost episode ends
    /// (`RelocalizationOptions::hold_lost_episode_only`; 2026-11-15-reloc-lookalike). Diagnostic
    /// `UR_SLAM_HOLD_EPISODE_SCANS=<n>`: n good scans end it instead of `lost_scans`.
    #[arg(long)]
    reloc_hold_episode: bool,
    /// slam-loc diagnostic: per relocalization search, one JSON line in this file with the
    /// truth, the candidates, the along-track information ratio at the truth and at the
    /// candidates, and the score profile of the search's cloud along the true heading (±8 m in
    /// 0.1 m steps; per step the best raw score over lateral ±0.5 m and heading ±0.05 rad, and
    /// that pose refined). Outputs are unchanged.
    #[arg(long)]
    reloc_diag: Option<PathBuf>,
    /// slam-loc: while the front end is lost and the slip gate closed, a held far candidate the
    /// front end's motion does not carry onto the next search is checked with the gyro heading,
    /// the wheel distance as a bound and a scan-to-scan match of the two search scans
    /// (`RelocalizationOptions::slip_gyro_verify`; 2026-11-16-donut-reloc).
    #[arg(long)]
    reloc_slip_gyro: bool,
    /// slam-loc diagnostic (2026-11-16-donut-reloc A/B): the slip-time check without the gate
    /// condition (`Localizer::slip_verify_any_gate`).
    #[arg(long)]
    reloc_slip_any_gate: bool,
    /// slam-loc diagnostic: consecutive pairs the slip-time check must verify before it applies
    /// (`Localizer::slip_verify_pairs`; 2 = a third agreeing search).
    #[arg(long, default_value_t = 1)]
    reloc_slip_pairs: usize,
    /// slam-loc diagnostic: after a slip-time Apply, carry the front end's velocity
    /// (`carry_velocity`) instead of the one the two search results measured
    /// (`Localizer::slip_verify_front_end_velocity`).
    #[arg(long)]
    reloc_slip_fe_velocity: bool,
    /// slam-loc diagnostic: after a slip-time Apply, search again as soon as after a Hold
    /// (`Localizer::slip_verify_fast_retry`).
    #[arg(long)]
    reloc_slip_fast_retry: bool,
    /// slam-loc diagnostic: carry a slip-time Apply to the new trajectory's first scan with the
    /// gyro and the measured velocity (`Localizer::slip_verify_gyro_anchor`).
    #[arg(long)]
    reloc_slip_gyro_anchor: bool,
    /// slam-loc diagnostic: the slip-time check without its scan-to-scan match (gyro heading and
    /// wheel-distance bound only; `Localizer::slip_verify_disc_only`).
    #[arg(long)]
    reloc_slip_disc_only: bool,
    /// slam-loc diagnostic: run and trace the slip-time check but never apply it
    /// (`Localizer::slip_verify_dry_run`; outputs other than the trace as with the option off).
    #[arg(long)]
    reloc_slip_dry_run: bool,
    /// slam-loc diagnostic (2026-11-16-donut-reloc): minimum score of a frozen-map constraint
    /// (`PoseGraphOptions::constraint.min_score`; stack 0.6).
    #[arg(long)]
    constraint_min_score: Option<f32>,
    /// slam-loc diagnostic: per relocalization search, the decision's inputs (local pose, held
    /// candidate, its carried-forward pose, gyro / wheel state, slip-time check) in
    /// `<out>.trace.csv`. Outputs are unchanged.
    #[arg(long)]
    reloc_trace: bool,
    /// slam-loc: a far result that differs from the estimate only along the track, beyond 3σ of
    /// what the wheel odometry allows since the map last pinned the along-track position, is
    /// refused (`RelocalizationOptions::along_odom_guard`; 2026-11-16-reloc-straight).
    #[arg(long)]
    reloc_along_guard: bool,
    /// slam-loc diagnostic: the along-track pin of `along_odom_guard` after every scan in
    /// `<out>.pin.csv` (pinned, distance, the estimate's and the wheel's travel, 1σ; also with the
    /// option off). Outputs are unchanged.
    #[arg(long)]
    pin_trace: bool,
    /// slam-loc diagnostic (2026-11-16-false-lost): per matched scan, the frozen-map score of its
    /// matching cloud raw and refined (the relocalization's refinement) at the estimate and at the
    /// truth, the raw score at the truth moved by each component of the estimate's error alone
    /// (along, lateral, heading in the truth's frame), near (< 5 m) and far points apart, and the
    /// lost counter, in `<out>.score.csv`. Outputs are unchanged.
    #[arg(long)]
    score_trace: bool,
    /// slam-loc: the along-track guard's test also on near results (Confirms): while the wheel pins
    /// the estimate's along-track position, a result within the confirm distance whose along-track
    /// offset exceeds 3σ of the pin is refused (`RelocalizationOptions::along_guard_near`;
    /// 2026-11-16-false-lost).
    #[arg(long)]
    reloc_along_guard_near: bool,
    /// slam-loc diagnostic (2026-11-16-false-lost A/B): a low-score scan is not counted towards
    /// the lost alarm when its refined score is at least the lost score and (1) the along-track
    /// pin holds, or (2) always (`Localizer::lost_refined_mode`; 0 = off).
    #[arg(long, default_value_t = 0)]
    lost_refined: u8,
    /// slam-loc: wheel slip in the along-track pin's bound, coefficient c [s²/m]: 1σ² gains
    /// (c × the range of the wheel's w²/2 since the pin, w its speed over the slip gate's window)²
    /// (`RelocalizationOptions::along_slip_coef`; 2026-11-16-guard-slip). A number, or `tire` = the
    /// real car's measured value of the run's tire set by its name (taped 0.0277, normal 0.0107,
    /// slick 0.0095, as `--gate-accel tire`). 0 = off.
    #[arg(long, default_value = "0")]
    reloc_along_slip: String,
}

/// Peak friction coefficient per tire set (HMCLab_Isaac62 sysid out/vehicle_params.yaml,
/// f1tenth_gym.<set>.mu), by the run-name suffix.
fn tire_mu(run: &str) -> f64 {
    if run.contains("_normal_") {
        1.3451
    } else if run.contains("_slick_") {
        0.5889
    } else {
        0.3836
    }
}

/// Wheel slip ratio per m/s² of longitudinal acceleration per tire set [s²/m], the larger of the
/// drive and brake fits (2026-11-16-guard-slip: sysid wheel speed against the GLIM truth at
/// gate-open samples), by the run-name suffix as `tire_mu`.
fn tire_slip_coef(run: &str) -> f64 {
    if run.contains("_normal_") {
        0.0107
    } else if run.contains("_slick_") {
        0.0095
    } else {
        0.0277
    }
}

fn load_odom_csv(
    path: &Path,
) -> Result<Vec<unicorn_slam_bench::dataset::Odom>, Box<dyn std::error::Error>> {
    let text = std::fs::read_to_string(path)?;
    let mut out = Vec::new();
    for line in text.lines().skip(1).filter(|l| !l.trim().is_empty()) {
        let v: Vec<f64> = line
            .split(',')
            .map(|x| x.trim().parse::<f64>())
            .collect::<Result<_, _>>()?;
        if v.len() < 6 {
            return Err(format!("{}: expected 6 columns: {line}", path.display()).into());
        }
        out.push(unicorn_slam_bench::dataset::Odom {
            time: v[0],
            pose: Pose2::new(v[1], v[2], v[3]),
            v: v[4],
            w: v[5],
        });
    }
    Ok(out)
}

fn load_imu_csv(
    path: &Path,
) -> Result<Vec<unicorn_slam_bench::dataset::Imu>, Box<dyn std::error::Error>> {
    let text = std::fs::read_to_string(path)?;
    let mut out = Vec::new();
    for line in text.lines().skip(1).filter(|l| !l.trim().is_empty()) {
        let v: Vec<f64> = line
            .split(',')
            .map(|x| x.trim().parse::<f64>())
            .collect::<Result<_, _>>()?;
        if v.len() < 2 {
            return Err(format!("{}: expected t,gyro_z: {line}", path.display()).into());
        }
        out.push(unicorn_slam_bench::dataset::Imu {
            time: v[0],
            gyro_z: v[1],
            ax: 0.0,
            ay: 0.0,
        });
    }
    // Events are merged by time (runner::events); keep the file's order for equal stamps.
    out.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    Ok(out)
}

fn mask_floor(d: &mut Dataset, a: &Args) -> (usize, usize) {
    let (lo, hi) = (
        a.floor_bearing_min.to_radians(),
        a.floor_bearing_max.to_radians(),
    );
    let (mut masked, mut total) = (0, 0);
    for s in d.scans.iter_mut() {
        for (i, r) in s.ranges.iter_mut().enumerate() {
            if !r.is_finite() {
                continue;
            }
            total += 1;
            let b = s.angle_min as f64 + i as f64 * s.angle_increment as f64;
            if b >= lo && b <= hi && (*r as f64) < a.floor_range {
                *r = f32::NAN;
                masked += 1;
            }
        }
    }
    (masked, total)
}

struct Row {
    t: f64,
    pose: Option<Pose2>,
    ns: u64,
    score: f32,
    reloc: bool,
    /// Wheel-slip gate open after this scan (None: no gate).
    gate: Option<bool>,
}

fn write_rows(path: &Path, rows: &[Row]) -> std::io::Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    writeln!(f, "t,x,y,theta,ms,score,reloc,gate")?;
    for r in rows {
        let (x, y, th) = r
            .pose
            .map_or((f64::NAN, f64::NAN, f64::NAN), |p| (p.x, p.y, p.theta));
        writeln!(
            f,
            "{:.6},{x:.6},{y:.6},{th:.6},{:.4},{:.4},{},{}",
            r.t,
            r.ns as f64 / 1e6,
            r.score,
            r.reloc as u8,
            r.gate.map_or("NaN", |g| if g { "1" } else { "0" })
        )?;
    }
    Ok(())
}

/// Starting velocity (tracking frame axes) for `--init-velocity` at the first scan.
fn initial_velocity(
    d: &Dataset,
    a: &Args,
    t: f64,
    p: Pose2,
) -> Result<Option<[f64; 2]>, Box<dyn std::error::Error>> {
    match a.init_velocity.as_str() {
        "none" => Ok(None),
        // Latest odometry speed at or before the scan, along the heading (no sideslip).
        "wheel" => Ok(d
            .odom
            .iter()
            .take_while(|o| o.time <= t)
            .last()
            .map(|o| [o.v, 0.0])),
        "truth" => {
            let h = 0.02;
            let (Some(p0), Some(p1)) = (interpolate(&d.truth, t - h), interpolate(&d.truth, t + h))
            else {
                return Ok(None);
            };
            let (vx, vy) = ((p1.x - p0.x) / (2.0 * h), (p1.y - p0.y) / (2.0 * h));
            let (s, c) = p.theta.sin_cos();
            Ok(Some([c * vx + s * vy, -s * vx + c * vy]))
        }
        other => Err(format!("unknown --init-velocity {other}").into()),
    }
}

fn run_slam_loc(
    d: &Dataset,
    a: &Args,
) -> Result<(Vec<Row>, serde_json::Value), Box<dyn std::error::Error>> {
    let map = a.map.as_deref().ok_or("--map is required")?;
    let mut local = LocalOptions::stack_localization();
    local.rotation_prior = RotationPrior::Prediction;
    local.use_imu_data = !a.no_imu && !d.imu.is_empty();
    let mut reloc = RelocalizationOptions::default();
    if let Some(s) = a.reloc_min_score {
        reloc.min_score = s;
    }
    reloc.hold_next_search_only = a.reloc_hold_next_search;
    reloc.hold_lost_episode_only = a.reloc_hold_episode;
    reloc.slip_gyro_verify = a.reloc_slip_gyro;
    reloc.along_odom_guard = a.reloc_along_guard;
    reloc.along_guard_near = a.reloc_along_guard_near;
    reloc.along_slip_coef = match a.reloc_along_slip.as_str() {
        "tire" => tire_slip_coef(&d.meta.name),
        v => v.parse::<f64>()?,
    };
    let gate_accel = match a.gate_accel.as_str() {
        "tire" => tire_mu(&d.meta.name) * 9.80665,
        v => v.parse::<f64>()?,
    };
    let floor_reject = if a.floor_reject {
        let mut f = FloorRejectOptions::real_car();
        if let Some(t) = a.floor_tol {
            f.tolerance = t;
        }
        f.fit = !a.floor_no_fit;
        if let Some(p) = &a.floor_prior {
            let v: Vec<f64> = p
                .split(',')
                .map(|x| x.trim().parse::<f64>())
                .collect::<Result<_, _>>()?;
            if v.len() != 4 {
                return Err("--floor-prior needs a0,b0,a_per_accel_x,b_per_accel_y".into());
            }
            (f.a0, f.b0, f.a_per_accel_x, f.b_per_accel_y) = (v[0], v[1], v[2], v[3]);
        }
        Some(f)
    } else {
        None
    };
    let mut graph = PoseGraphOptions::stack_localization();
    // Diagnostic (2026-11-15-slam-jumps): pure-localization trimmer size (stack: 3 submaps).
    if let Some(k) = std::env::var("UR_SLAM_KEEP_SUBMAPS")
        .ok()
        .and_then(|v| v.parse().ok())
    {
        graph.max_submaps_to_keep = k;
    }
    if let Some(s) = a.constraint_min_score {
        graph.constraint.min_score = s;
    }
    let opts = LocalizerOptions {
        local,
        graph,
        use_odometry: !a.no_odom && !d.odom.is_empty(),
        relocalization: (!a.no_reloc).then_some(reloc),
        odom_scale_sigma: a.odom_scale_sigma,
        position_floor_sigma: 0.035,
        odom_scale_from_map: true,
        odom_scale_residual_sigma: 0.005,
        along_gate: true,
        odom_speed_only: a.odom_speed_only,
        slip_gate: a.slip_gate.then_some(SlipGateOptions {
            max_speed_error: a.gate_speed,
            max_accel: gate_accel,
            hold_s: a.gate_hold,
            window_s: a.gate_window,
        }),
        carry_velocity: a.carry_velocity,
        ros_map_distance_gate: a.ros_map_distance_gate,
        slip_gate_settled_check: a.gate_settled_check,
        floor_reject,
    };
    let frozen = FrozenMap::load(map, local.submaps.resolution)?;
    let mut loc = Localizer::new(frozen, opts, d.laser_to_base());
    if a.gate_trace {
        loc.enable_gate_trace();
    }
    if let Some(n) = std::env::var("UR_SLAM_HOLD_EPISODE_SCANS")
        .ok()
        .and_then(|v| v.parse().ok())
    {
        loc.hold_episode_scans_override = Some(n);
    }
    loc.slip_verify_any_gate = a.reloc_slip_any_gate;
    loc.slip_verify_pairs = a.reloc_slip_pairs;
    loc.slip_verify_front_end_velocity = a.reloc_slip_fe_velocity;
    loc.slip_verify_fast_retry = a.reloc_slip_fast_retry;
    loc.slip_verify_gyro_anchor = a.reloc_slip_gyro_anchor;
    loc.slip_verify_disc_only = a.reloc_slip_disc_only;
    loc.slip_verify_dry_run = a.reloc_slip_dry_run;
    loc.lost_refined_mode = a.lost_refined;
    let mut trace_rows = String::from(
        "t,verdict,decision,slip_applied,local_x,local_y,local_theta,scan,gyro_yaw,wheel_m,last_good_scan,last_gate_open_scan,\
         cand_x,cand_y,cand_theta,cand_local_x,cand_local_y,cand_local_theta,cand_scan,cand_t,cand_gyro_yaw,cand_wheel_m,\
         pred_x,pred_y,pred_theta,slip_heading_err,slip_dist_m,slip_reach_m,slip_lost_through,slip_slip_through,slip_ok,\
         scan_dist_m,scan_angle,scan_score,scan_rel_x,scan_rel_y,scan_rel_theta,\
         est_info_ratio,unobserved_along_m,lost_scans,gate_open,cov_along_sigma,pin_scan,pin_t,pin_dist_m,pin_along_m,\
         pin_wheel_m,pin_sigma_m,d_along,d_lat,d_theta,pinned,travel_err_m,bound_m,refuse,found_info_ratio\n",
    );
    let mut diag = match &a.reloc_diag {
        Some(p) => {
            loc.record_search_cloud = true;
            Some(std::io::BufWriter::new(std::fs::File::create(p)?))
        }
        None => None,
    };
    let info_prior = local.nonlinear.translation_weight.powi(2);
    let mut rows = Vec::with_capacity(d.scans.len());
    let mut first = true;
    // Every relocalization search: t, verdict, best/second score, accepted pose, decision,
    // offset from the estimate, applied, estimate (diagnostics for the threshold sweep).
    let mut searches = String::from(
        "t,verdict,best_score,second_score,acc_x,acc_y,acc_theta,acc_score,cur_score,decision,offset_m,offset_rad,applied,est_x,est_y,est_theta,best_x,best_y,best_theta,second_x,second_y,second_theta\n",
    );
    let mut attempts = 0usize;
    let mut init_v: Option<[f64; 2]> = None;
    let mut floor_rows = String::from("t,a,b,prior_a,prior_b,fitted,inliers,removed,fx,fy\n");
    let mut pin_rows =
        String::from("t,x,y,theta,score,gate,pinned,pin_t,dist_m,along_m,wheel_m,sigma_m,slip_j\n");
    let mut score_rows = String::from(
        "t,x,y,theta,tx,ty,ttheta,n,far5,far10,raw_e,ref_e,ref_e_x,ref_e_y,ref_e_theta,raw_t,ref_t,\
         ref_t_x,ref_t_y,ref_t_theta,e_along,e_lat,e_head,raw_t_along,raw_t_lat,raw_t_head,raw_e_near,\
         raw_e_far,raw_t_near,raw_t_far,lost,gate,along_obs,info_ratio,unobs_m,reloc,pin_holds,pin_bound\n",
    );
    if a.score_trace {
        loc.record_scan_cloud = true;
    }
    for (_, _, e) in events(d) {
        match e {
            Event::Imu(i) => {
                loc.add_imu(ImuSample {
                    time: d.imu[i].time,
                    gyro_z: d.imu[i].gyro_z,
                });
                if !a.floor_no_accel {
                    loc.add_accel(d.imu[i].time, d.imu[i].ax, d.imu[i].ay);
                }
            }
            Event::Odom(i) => loc.add_odometry(OdometrySample {
                time: d.odom[i].time,
                pose: d.odom[i].pose,
            }),
            Event::Scan(i) => {
                let s = &d.scans[i];
                if first && !d.truth.is_empty() && s.time < d.truth[0].0 {
                    // Scans before the first GT sample (a bag whose recorder subscribed to the
                    // truth after the scan): skipped until the initial pose is known.
                    rows.push(Row {
                        t: s.time,
                        pose: None,
                        ns: 0,
                        score: f32::NAN,
                        reloc: false,
                        gate: None,
                    });
                    continue;
                }
                if first {
                    first = false;
                    let p = interpolate(&d.truth, s.time).ok_or("no truth at the first scan")?;
                    init_v = initial_velocity(d, a, s.time, p)?;
                    let p = match &a.init_offset {
                        Some(o) => {
                            let v: Vec<f64> = o
                                .split(',')
                                .map(|x| x.trim().parse::<f64>())
                                .collect::<Result<_, _>>()?;
                            if v.len() != 3 {
                                return Err("--init-offset needs dx,dy,dtheta".into());
                            }
                            p.compose(&Pose2::new(v[0], v[1], v[2]))
                        }
                        None => p,
                    };
                    loc.set_initial_pose(p);
                    if let Some(v) = init_v {
                        loc.set_initial_velocity(v);
                    }
                }
                let t0 = Instant::now();
                let r = loc.add_scan(s);
                let ns = t0.elapsed().as_nanos() as u64;
                if let (true, Some(l)) = (a.floor_trace, loc.floor.as_ref().and_then(|f| f.last)) {
                    floor_rows.push_str(&format!(
                        "{:.6},{:.6},{:.6},{:.6},{:.6},{},{},{},{:.4},{:.4}\n",
                        l.time, l.a, l.b, l.prior_a, l.prior_b, l.fitted as u8, l.inliers,
                        l.removed, l.accel[0], l.accel[1]
                    ));
                }
                rows.push(Row {
                    t: s.time,
                    pose: r.map(|r| r.pose),
                    ns,
                    score: r.map_or(f32::NAN, |r| r.map_score),
                    reloc: r.is_some_and(|r| r.relocalized),
                    gate: opts.slip_gate.map(|_| loc.slip_gate_open()),
                });
                if let (true, Some(rr), Some(cloud)) =
                    (a.score_trace, r, loc.last_scan_cloud.take())
                {
                    // The estimate the scan was scored at: before the correction on a scan that
                    // applied one (the result then carries the corrected pose).
                    let e = if rr.relocalized {
                        loc.last_search_estimate.unwrap_or(rr.pose)
                    } else {
                        rr.pose
                    };
                    let p3 = |p: Option<Pose2>| match p {
                        Some(p) => format!("{:.4},{:.4},{:.6}", p.x, p.y, p.theta),
                        None => "NaN,NaN,NaN".to_string(),
                    };
                    let sc = |v: Option<f32>| v.map_or("NaN".to_string(), |v| format!("{v:.4}"));
                    // Near (< 5 m from the tracking frame) and far points, scored apart.
                    let near: Vec<[f32; 2]> = cloud
                        .iter()
                        .copied()
                        .filter(|p| p[0].hypot(p[1]) < 5.0)
                        .collect();
                    let farp: Vec<[f32; 2]> = cloud
                        .iter()
                        .copied()
                        .filter(|p| p[0].hypot(p[1]) >= 5.0)
                        .collect();
                    let far = |k: f32| {
                        cloud.iter().filter(|p| p[0].hypot(p[1]) >= k).count() as f64
                            / cloud.len().max(1) as f64
                    };
                    let sub =
                        |p: &Pose2, c: &[[f32; 2]]| (!c.is_empty()).then(|| loc.map_score(p, c));
                    let re = loc.refined_map_score(&e, &cloud);
                    let tp = interpolate(&d.truth, s.time);
                    let rt = tp.and_then(|t| loc.refined_map_score(&t, &cloud));
                    // The estimate's error in the truth's frame, and the raw score at the truth moved
                    // by one component of it at a time.
                    let er = tp.map(|t| t.inverse().compose(&e));
                    let one = |k: usize| {
                        tp.zip(er).map(|(t, q)| {
                            let m = match k {
                                0 => Pose2::new(q.x, 0.0, 0.0),
                                1 => Pose2::new(0.0, q.y, 0.0),
                                _ => Pose2::new(0.0, 0.0, q.theta),
                            };
                            loc.map_score(&t.compose(&m), &cloud)
                        })
                    };
                    let (obs, info, unobs) = loc.along_state();
                    score_rows.push_str(&format!(
                        "{:.6},{},{},{},{:.4},{:.4},{:.4},{},{},{},{},{},{:.5},{:.5},{:.6},{},{},{},{},{},{},{},{},{},{},{:.4},{:.3},{},{},{:.4}\n",
                        s.time,
                        p3(Some(e)),
                        p3(tp),
                        cloud.len(),
                        far(5.0),
                        far(10.0),
                        rr.map_score,
                        sc(re.map(|x| x.0)),
                        p3(re.map(|x| x.1)),
                        sc(tp.map(|t| loc.map_score(&t, &cloud))),
                        sc(rt.map(|x| x.0)),
                        p3(rt.map(|x| x.1)),
                        er.map_or(f64::NAN, |q| q.x),
                        er.map_or(f64::NAN, |q| q.y),
                        er.map_or(f64::NAN, |q| q.theta),
                        sc(one(0)),
                        sc(one(1)),
                        sc(one(2)),
                        sc(sub(&e, &near)),
                        sc(sub(&e, &farp)),
                        sc(tp.and_then(|t| sub(&t, &near))),
                        sc(tp.and_then(|t| sub(&t, &farp))),
                        loc.lost_scans(),
                        loc.slip_gate_open() as u8,
                        obs as u8,
                        info,
                        unobs,
                        rr.relocalized as u8,
                        loc.pin_holds() as u8,
                        loc.along_pin().map_or(f64::NAN, |p| 3.0 * p.1)
                    ));
                }
                if let (true, Some(rr)) = (a.pin_trace, r) {
                    let pin = loc.along_pin();
                    let g = |v: Option<f64>| v.map_or("NaN".to_string(), |v| format!("{v:.4}"));
                    pin_rows.push_str(&format!(
                        "{:.6},{:.4},{:.4},{:.4},{:.4},{},{},{},{},{},{},{},{}\n",
                        s.time,
                        rr.pose.x,
                        rr.pose.y,
                        rr.pose.theta,
                        rr.map_score,
                        loc.slip_gate_open() as u8,
                        pin.is_some() as u8,
                        g(pin.map(|p| p.0.time)),
                        g(pin.map(|p| p.0.dist_m)),
                        g(pin.map(|p| p.0.along_m)),
                        g(pin.map(|p| p.0.wheel_m)),
                        g(pin.map(|p| p.1)),
                        g(pin.map(|p| p.0.slip_j)),
                    ));
                }
                if loc.reloc_stats.attempts != attempts {
                    attempts = loc.reloc_stats.attempts;
                    if let Some(o) = loc.last_search {
                        let nan3 = (f64::NAN, f64::NAN, f64::NAN);
                        let (ax, ay, at) = o.accepted.map_or(nan3, |p| (p.x, p.y, p.theta));
                        let (ex, ey, et) = loc
                            .last_search_estimate
                            .map_or(nan3, |p| (p.x, p.y, p.theta));
                        let (dec, om, or) = loc
                            .last_reloc_decision
                            .map_or(("none".to_string(), f64::NAN, f64::NAN), |(dd, m, r)| {
                                (format!("{dd:?}"), m, r)
                            });
                        let sc = |x: Option<(Pose2, f32)>| x.map_or(f32::NAN, |b| b.1);
                        let (bx, by, bt) = o.best.map_or(nan3, |(p, _)| (p.x, p.y, p.theta));
                        let (sx, sy, st) = o.second.map_or(nan3, |(p, _)| (p.x, p.y, p.theta));
                        searches.push_str(&format!(
                            "{:.6},{:?},{:.4},{:.4},{ax:.6},{ay:.6},{at:.6},{:.4},{:.4},{dec},{om:.4},{or:.5},{},{ex:.6},{ey:.6},{et:.6},{bx:.6},{by:.6},{bt:.6},{sx:.6},{sy:.6},{st:.6}\n",
                            s.time,
                            o.verdict,
                            sc(o.best),
                            sc(o.second),
                            o.accepted_score.unwrap_or(f32::NAN),
                            o.current_score.unwrap_or(f32::NAN),
                            r.is_some_and(|r| r.relocalized) as u8,
                        ));
                        if a.reloc_trace {
                            let f =
                                |x: Option<f64>| x.map_or("NaN".to_string(), |v| format!("{v:.6}"));
                            let u =
                                |x: Option<usize>| x.map_or("NaN".to_string(), |v| v.to_string());
                            let p3 = |p: Option<Pose2>| match p {
                                Some(p) => format!("{:.6},{:.6},{:.6}", p.x, p.y, p.theta),
                                None => "NaN,NaN,NaN".to_string(),
                            };
                            let tr = loc.last_decide;
                            let aux = tr.and_then(|t| t.aux);
                            let cand = tr.and_then(|t| t.candidate);
                            let caux = cand.and_then(|c| c.2);
                            let sl = tr.and_then(|t| t.slip);
                            trace_rows.push_str(&format!(
                                "{:.6},{:?},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                                s.time,
                                o.verdict,
                                tr.map_or("none".to_string(), |t| format!("{:?}", t.decision)),
                                tr.is_some_and(|t| t.slip_applied) as u8,
                                p3(tr.map(|t| t.local)),
                                u(aux.map(|x| x.scan)),
                                f(aux.and_then(|x| x.gyro_yaw)),
                                f(aux.and_then(|x| x.wheel_m)),
                                u(aux.and_then(|x| x.last_good_scan)),
                                u(aux.and_then(|x| x.last_gate_open_scan)),
                                p3(cand.map(|c| c.0)),
                                p3(cand.map(|c| c.1)),
                                u(caux.map(|x| x.scan)),
                                f(caux.map(|x| x.time)),
                                f(caux.and_then(|x| x.gyro_yaw)),
                                f(caux.and_then(|x| x.wheel_m)),
                                p3(tr.and_then(|t| t.predicted)),
                                f(sl.map(|x| x.heading_err)),
                                f(sl.map(|x| x.dist_m)),
                                f(sl.map(|x| x.reach_m)),
                                u(sl.map(|x| x.lost_through as usize)),
                                u(sl.map(|x| x.slip_through as usize)),
                                u(sl.map(|x| x.ok as usize)),
                                f(sl.map(|x| x.scan_dist_m)),
                                f(sl.map(|x| x.scan_angle)),
                                f(sl.map(|x| x.scan_score as f64)),
                                p3(sl.and_then(|x| x.scan_rel)),
                            ));
                            // Along-track guard (`along_odom_guard`; recorded with the option off).
                            let pin = aux.and_then(|x| x.pin);
                            let al = tr.and_then(|t| t.along);
                            trace_rows.push_str(&format!(
                                ",{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
                                f(aux.map(|x| x.info_ratio)),
                                f(aux.map(|x| x.unobserved_along_m)),
                                u(aux.map(|x| x.lost_scans)),
                                u(aux.map(|x| x.gate_open as usize)),
                                f(aux.map(|x| x.cov_along_sigma_m)),
                                u(pin.map(|p| p.scan)),
                                f(pin.map(|p| p.time)),
                                f(pin.map(|p| p.dist_m)),
                                f(pin.map(|p| p.along_m)),
                                f(pin.map(|p| p.wheel_m)),
                                f(aux.map(|x| x.pin_sigma_m)),
                                f(al.map(|x| x.along_m)),
                                f(al.map(|x| x.lateral_m)),
                                f(al.map(|x| x.dtheta)),
                                u(al.map(|x| x.pinned as usize)),
                                f(al.map(|x| x.travel_err_m)),
                                f(al.map(|x| x.bound_m)),
                                u(al.map(|x| x.refuse as usize)),
                                f(tr.and_then(|t| t.found_info_ratio)),
                            ));
                        }
                        if let (Some(w), Some(cloud), Some(tp), Some(ctx)) = (
                            diag.as_mut(),
                            loc.last_search_cloud.take(),
                            interpolate(&d.truth, s.time),
                            loc.relocalization_context(),
                        ) {
                            let pj = |p: Option<Pose2>| p.map(|p| [p.x, p.y, p.theta]);
                            let info = |p: Option<Pose2>| {
                                p.and_then(|p| ctx.along_info_ratio(&p, &cloud, info_prior))
                            };
                            // Profile likelihood along the true heading: per along-track shift the
                            // best raw score over lateral ±0.5 m (0.05 m) and heading ±0.05 rad
                            // (0.0125 rad), and that pose refined (start = the best raw pose).
                            let mut prof = Vec::new();
                            for k in -80..=80 {
                                let sh = 0.1 * k as f64;
                                let mut bp = (f32::MIN, tp.compose(&Pose2::new(sh, 0.0, 0.0)));
                                for li in -10..=10 {
                                    for hi in -4..=4 {
                                        let p = tp.compose(&Pose2::new(
                                            sh,
                                            0.05 * li as f64,
                                            0.0125 * hi as f64,
                                        ));
                                        let sc = ctx.raw_score(&p, &cloud);
                                        if sc > bp.0 {
                                            bp = (sc, p);
                                        }
                                    }
                                }
                                let (rs, rp) =
                                    ctx.refined_score(&bp.1, &cloud).unwrap_or((f32::NAN, bp.1));
                                let q = tp.inverse().compose(&rp);
                                let qb = tp.inverse().compose(&bp.1);
                                prof.push([sh, bp.0 as f64, rs as f64, q.x, q.y, q.theta, qb.y]);
                            }
                            let truth_ref = ctx.refined_score(&tp, &cloud);
                            let line = json!({
                                "t": s.time, "verdict": format!("{:?}", o.verdict),
                                "decision": loc.last_reloc_decision.map(|x| format!("{:?}", x.0)),
                                "applied": r.is_some_and(|r| r.relocalized),
                                "truth": pj(Some(tp)), "est": pj(loc.last_search_estimate),
                                "acc": pj(o.accepted), "best": pj(o.best.map(|b| b.0)),
                                "second": pj(o.second.map(|b| b.0)),
                                "best_score": o.best.map(|b| b.1), "second_score": o.second.map(|b| b.1),
                                "acc_score": o.accepted_score, "cur_score": o.current_score,
                                "truth_raw_score": ctx.raw_score(&tp, &cloud),
                                "truth_refined_score": truth_ref.map(|x| x.0),
                                "truth_refined_pose": pj(truth_ref.map(|x| x.1)),
                                "info_truth": info(Some(tp)), "info_acc": info(o.accepted),
                                "info_best": info(o.best.map(|b| b.0)), "info_est": info(loc.last_search_estimate),
                                "info_second": info(o.second.map(|b| b.0)),
                                "info_prior": info_prior, "cloud_points": cloud.len(),
                                "profile": prof,
                            });
                            writeln!(w, "{line}")?;
                        }
                    }
                }
            }
        }
    }
    std::fs::write(a.out.with_extension("reloc.csv"), &searches)?;
    if a.reloc_trace {
        std::fs::write(a.out.with_extension("trace.csv"), &trace_rows)?;
    }
    if a.pin_trace {
        std::fs::write(a.out.with_extension("pin.csv"), &pin_rows)?;
    }
    if a.score_trace {
        std::fs::write(a.out.with_extension("score.csv"), &score_rows)?;
    }
    if a.floor_trace && loc.floor.is_some() {
        std::fs::write(a.out.with_extension("floor.csv"), &floor_rows)?;
    }
    if let Some(tr) = loc.gate_trace.as_ref() {
        // kind: 0 friction limit (a = wheel speed, b = wheel acceleration, c = v × yaw rate),
        // 1 speed (a = mean wheel speed, b, c = scan-matched forward / left velocity).
        let mut f =
            std::io::BufWriter::new(std::fs::File::create(a.out.with_extension("gate.csv"))?);
        writeln!(
            f,
            "t,kind,triggered,open_before,open_after,a,b,c,along_observed,unobserved_along_m,info_ratio,counted"
        )?;
        for e in tr {
            writeln!(
                f,
                "{:.6},{},{},{},{},{:.5},{:.5},{:.5},{},{:.4},{:.4},{}",
                e.time,
                e.speed_check as u8,
                e.triggered as u8,
                e.open_before as u8,
                e.open_after as u8,
                e.a,
                e.b,
                e.c,
                e.along_observed as u8,
                e.unobserved_along_m,
                e.along_info_ratio,
                e.counted as u8
            )?;
        }
        f.flush()?;
    }
    let g = loc.graph_stats();
    let rs = &loc.reloc_stats;
    let gs = &loc.gate_stats;
    let gate = opts.slip_gate.map(|g| {
        json!({ "max_speed_error": g.max_speed_error, "max_accel": g.max_accel, "hold_s": g.hold_s, "window_s": g.window_s })
    });
    let slip_verify = json!({ "reloc_slip_gyro_verify": reloc.slip_gyro_verify,
        "any_gate": loc.slip_verify_any_gate, "pairs": loc.slip_verify_pairs,
        "front_end_velocity": loc.slip_verify_front_end_velocity, "fast_retry": loc.slip_verify_fast_retry,
        "gyro_anchor": loc.slip_verify_gyro_anchor, "disc_only": loc.slip_verify_disc_only, "dry_run": loc.slip_verify_dry_run, "verified_slip": rs.verified_slip,
        "constraint_min_score": opts.graph.constraint.min_score });
    // 2026-11-16-false-lost: the near-result guard and the diagnostic refined lost test.
    let false_lost = json!({ "reloc_along_guard_near": reloc.along_guard_near,
        "refused_near": rs.refused_near, "lost_refined_mode": loc.lost_refined_mode,
        "lost_spared": loc.lost_spared });
    // 2026-11-16-guard-slip: the slip term of the along-track pin's bound.
    let guard_slip = json!({ "reloc_along_slip_coef": reloc.along_slip_coef });
    let mut stats = json!({
        "false_lost": false_lost,
        "slip_verify": slip_verify,
        "options": { "use_odometry": opts.use_odometry, "use_imu": local.use_imu_data, "relocalization": opts.relocalization.is_some(),
                     "rotation_prior": "prediction", "odom_scale_sigma": opts.odom_scale_sigma, "position_floor_sigma": opts.position_floor_sigma,
                     "graph": "synchronous (scan thread)", "odom_csv": a.odom_csv, "odom_speed_only": opts.odom_speed_only,
                     "slip_gate": gate, "carry_velocity": opts.carry_velocity, "init_velocity": a.init_velocity,
                     "reloc_min_score": opts.relocalization.map(|r| r.min_score), "scan_time_offset": a.scan_time_offset, "init_offset": a.init_offset,
                     "ros_map_distance_gate": opts.ros_map_distance_gate, "max_submaps_to_keep": opts.graph.max_submaps_to_keep,
                     "slip_gate_settled_check": opts.slip_gate_settled_check, "imu_csv": a.imu_csv,
                     "reloc_hold_next_search_only": reloc.hold_next_search_only,
                     "reloc_hold_lost_episode_only": reloc.hold_lost_episode_only,
                     "reloc_along_odom_guard": reloc.along_odom_guard,
                     "hold_episode_scans_override": loc.hold_episode_scans_override,
                     "floor_reject": opts.floor_reject.map(|f| json!({ "a0": f.a0, "b0": f.b0,
                        "a_per_accel_x": f.a_per_accel_x, "b_per_accel_y": f.b_per_accel_y, "tolerance": f.tolerance,
                        "max_range": f.max_range, "search_window": f.search_window, "min_inliers": f.min_inliers,
                        "min_span_deg": f.min_span_rad.to_degrees(), "accel_tau_s": f.accel_tau_s, "fit": f.fit,
                        "min_range": f.min_range, "accel": !a.floor_no_accel })) },
        "floor_reject": loc.floor.as_ref().map(|f| json!({ "scans": f.stats.scans, "fitted": f.stats.fitted,
                        "removed": f.stats.removed, "finite": f.stats.finite })),
        "initial_velocity_body": init_v,
        "gate": { "samples": gs.samples, "closed_samples": gs.closed_samples, "accel_triggers": gs.accel_triggers,
                  "speed_triggers": gs.speed_triggers, "closures": gs.closures },
        "odom_scale": loc.odom_scale(),
        "graph": { "optimizations": g.optimizations, "constraint_searches": g.constraint_searches,
                   "inter_constraints": g.inter_constraints, "gated": g.gated, "last_solve_ms": g.last_solve_ms },
        "reloc": { "attempts": rs.attempts, "accepted": rs.accepted, "rejected_ambiguous": rs.rejected_ambiguous,
                   "rejected_score": rs.rejected_score, "confirmed": rs.confirmed, "verified": rs.verified, "kept": rs.kept,
                   "held": rs.held, "refused": rs.refused, "total_ms": rs.total_ms },
    });
    if let Some(m) = stats.as_object_mut() {
        m.insert("guard_slip".into(), guard_slip);
    }
    Ok((rows, stats))
}

fn run_pf(
    d: &Dataset,
    a: &Args,
) -> Result<(Vec<Row>, serde_json::Value), Box<dyn std::error::Error>> {
    let map = a.map.as_deref().ok_or("--map is required")?;
    let mut params = PfParams::from_ros_yaml(&std::fs::read_to_string(&a.pf_yaml)?)?;
    // Masked and invalid beams are NaN in these datasets; the original would score them as
    // 0 m readings, so they are always left out (fix_pf_skip_nan). No-return beams are +inf and
    // score as max-range readings, as in the original.
    params.fix_pf_skip_nan = true;
    for f in a.pf_fix.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        match f {
            "nan_as_max" => params.fix_pf_nan_as_max = true,
            "covariance" => params.fix_pf_covariance = true,
            "circular_mean" => params.fix_pf_circular_mean = true,
            "laser_velocity" => params.fix_pf_laser_velocity = true,
            other => return Err(format!("unknown pf fix {other}").into()),
        }
    }
    let gyro = match a.pf_yaw.as_str() {
        "odom" => false,
        "gyro" => true,
        other => return Err(format!("unknown --pf-yaw {other}").into()),
    };
    let grid = OccupancyGrid::from_map_yaml(map)?;
    let mut pf = ParticleFilter::new(
        params.clone(),
        OdomModel::Velocity,
        &grid,
        ChaChaPfRng::seed(a.pf_seed),
        a.pf_threads,
    )?;
    let l2b = d.laser_to_base();
    pf.set_base_to_laser(l2b.x, l2b.y, l2b.theta);
    let mut rows = Vec::with_capacity(d.scans.len());
    let (mut v, mut w_odom, mut w_gyro) = (0.0, 0.0, 0.0);
    let mut initialised = false;
    for (_, _, e) in events(d) {
        match e {
            Event::Odom(i) => (v, w_odom) = (d.odom[i].v, d.odom[i].w),
            Event::Imu(i) => w_gyro = d.imu[i].gyro_z,
            Event::Scan(i) => {
                let s = &d.scans[i];
                let n = s.ranges.len();
                let mid = s.time - s.time_increment as f64 * (n as f64 - 1.0) * 0.5;
                if !initialised {
                    let b = interpolate(&d.truth, mid).ok_or("no truth at the first scan")?;
                    let lp = b.compose(&l2b);
                    pf.initialize_pose(lp.x, lp.y, lp.theta);
                    initialised = true;
                }
                let t0 = Instant::now();
                pf.odom_cb([0.0; 3], v, if gyro { w_gyro } else { w_odom });
                let amax = s.angle_min as f64 + s.angle_increment as f64 * (n as f64 - 1.0);
                let up = pf.lidar_cb(&ScanInput {
                    stamp: mid,
                    angle_min: s.angle_min as f64,
                    angle_max: amax,
                    ranges: &s.ranges,
                })?;
                let ns = t0.elapsed().as_nanos() as u64;
                let pose = up
                    .and_then(|u| u.odom)
                    .map(|o| Pose2::new(o.pose[0], o.pose[1], o.pose[2]));
                rows.push(Row {
                    t: mid,
                    pose,
                    ns,
                    score: pf.downsampled_angles().len() as f32,
                    reloc: false,
                    gate: None,
                });
            }
        }
    }
    let stats = json!({
        "options": { "pf_yaml": a.pf_yaml, "yaw_rate": a.pf_yaw, "seed": a.pf_seed, "threads": a.pf_threads,
                     "max_particles": params.max_particles, "angle_step": params.angle_step, "max_range": params.max_range,
                     "fix_pf_skip_nan": params.fix_pf_skip_nan, "fix_pf_nan_as_max": params.fix_pf_nan_as_max,
                     "fix_pf_circular_mean": params.fix_pf_circular_mean, "fix_pf_laser_velocity": params.fix_pf_laser_velocity,
                     "score_column": "beams used by the sensor model" },
        "degenerate_updates": pf.degenerate_updates(),
        "iterations": pf.iterations(),
    });
    Ok((rows, stats))
}

fn run_slam_map(
    d: &Dataset,
    a: &Args,
) -> Result<(Vec<Row>, serde_json::Value), Box<dyn std::error::Error>> {
    // run_mapping reads its configuration from the environment (run_global::Config); the final
    // mapping configuration is wheel odometry in the extrapolator + rotation prior at the
    // prediction. Set before any thread exists.
    if !a.no_odom {
        std::env::set_var("UR_SLAM_ODOM", "1");
    }
    std::env::set_var("UR_SLAM_ROT_PRIOR", "prediction");
    let online = a.out.with_extension("online.csv");
    std::env::set_var("UR_SLAM_ONLINE_OUT", &online);
    let r = unicorn_slam_bench::run_global::run_mapping(d)?;
    if let (true, Some(m)) = (a.write_map, &r.map) {
        m.write_pgm(&a.out.with_extension("pgm"), &a.out.with_extension("yaml"))?;
    }
    let rows = r
        .traj
        .iter()
        .map(|(t, p)| Row {
            t: *t,
            pose: Some(*p),
            ns: 0,
            score: f32::NAN,
            reloc: false,
            gate: None,
        })
        .collect();
    let stats = json!({
        "options": { "use_odometry": !a.no_odom, "rotation_prior": "prediction", "anchor": "first truth pose (re-anchored in the analysis)" },
        "online_csv": online,
        "run": r.stats,
    });
    Ok((rows, stats))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a = Args::parse();
    let mut d = Dataset::load(&a.data)?;
    if let Some(p) = &a.odom_csv {
        d.odom = load_odom_csv(p)?;
    }
    if let Some(p) = &a.imu_csv {
        d.imu = load_imu_csv(p)?;
    }
    if a.scan_time_offset != 0.0 {
        for s in d.scans.iter_mut() {
            s.time += a.scan_time_offset;
        }
    }
    let (masked, total) = if a.floor_mask {
        mask_floor(&mut d, &a)
    } else {
        (0, 0)
    };
    let wall = Instant::now();
    let (rows, mut stats) = match a.method.as_str() {
        "slam-loc" => run_slam_loc(&d, &a)?,
        "pf" => run_pf(&d, &a)?,
        "slam-map" => run_slam_map(&d, &a)?,
        other => return Err(format!("unknown method {other}").into()),
    };
    let wall_s = wall.elapsed().as_secs_f64();
    if let Some(dir) = a.out.parent() {
        std::fs::create_dir_all(dir)?;
    }
    write_rows(&a.out.with_extension("csv"), &rows)?;
    let ns: Vec<u64> = rows.iter().filter(|r| r.ns > 0).map(|r| r.ns).collect();
    let o = stats.as_object_mut().unwrap();
    o.insert("method".into(), json!(a.method));
    o.insert("dataset".into(), json!(d.meta.name));
    o.insert("scans".into(), json!(d.scans.len()));
    o.insert(
        "poses".into(),
        json!(rows.iter().filter(|r| r.pose.is_some()).count()),
    );
    o.insert("latency".into(), json!(latency(&ns)));
    o.insert("wall_s".into(), json!(wall_s));
    o.insert(
        "floor_mask".into(),
        json!({ "on": a.floor_mask, "bearing_deg": [a.floor_bearing_min, a.floor_bearing_max],
        "range_m": a.floor_range, "masked_beams": masked, "finite_beams": total }),
    );
    let text = serde_json::to_string_pretty(&stats)?;
    std::fs::write(a.out.with_extension("json"), &text)?;
    println!("{}", serde_json::to_string(&stats)?);
    Ok(())
}
