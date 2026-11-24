//! Port of `global_racetrajectory_optimization/trajectory_optimizer.py` and the helpers it calls on the
//! default path (`prep_track`, `import_track`, `check_traj`, `calc_min_bound_dists`).
//!
//! `curv_opt_type = "mintime"` (casadi/IPOPT) and plain `"mincurv"` are not ported; see the report.

use crate::config::VehicleConfig;
use crate::np::{amax, amin};
use crate::tph::{self, TphError, Track, P2};
use crate::vel_planner::{calc_vel_profile, GgSource, VelError, VelInput};
use std::time::Instant;

#[derive(Debug, thiserror::Error)]
pub enum OptimizerError {
    #[error(transparent)]
    Tph(#[from] TphError),
    #[error(transparent)]
    Vel(#[from] VelError),
    #[error("lap time needs the square root of a negative number")]
    LapTime,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurvOptType {
    MincurvIqp,
    ShortestPath,
}

/// The output of `prep_track`.
#[derive(Debug, Clone)]
pub struct PreparedTrack {
    pub reftrack: Vec<Track>,
    pub normvec: Vec<P2>,
    pub system: tph::SplineSystem,
}

/// `helper_funcs_glob.import_track` warning for narrow tracks.
pub fn import_track_warning(reftrack: &[Track], width_veh: f64) -> Option<String> {
    let widths: Vec<f64> = reftrack.iter().map(|p| p[2] + p[3]).collect();
    let w_tr_min = amin(&widths);
    (w_tr_min < width_veh + 0.5)
        .then(|| format!("WARNING: Minimum track width {w_tr_min:.2}m is close to or smaller than vehicle width!"))
}

/// `helper_funcs_glob.prep_track` with `min_width=None`, the only value `trajectory_optimizer` passes.
pub fn prep_track(reftrack_imp: &[Track], cfg: &VehicleConfig) -> Result<PreparedTrack, TphError> {
    let reftrack = tph::spline_approximation(
        reftrack_imp,
        cfg.reg_smooth_opts.k_reg,
        cfg.reg_smooth_opts.s_reg,
        cfg.stepsize_opts.stepsize_prep,
        cfg.stepsize_opts.stepsize_reg,
    )?;
    let mut cl: Vec<P2> = reftrack.iter().map(|p| [p[0], p[1]]).collect();
    cl.push(cl[0]);
    let spl = tph::calc_splines(&cl, true)?;
    Ok(PreparedTrack {
        reftrack,
        normvec: spl.normvec,
        system: spl.system,
    })
}

#[derive(Debug, Clone, Default)]
pub struct OptimizerTimings {
    pub optimization_s: f64,
    pub raceline_s: f64,
    pub velocity_s: f64,
    pub check_s: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Trajectory {
    /// Closed `[s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2]`: last row repeats the first with
    /// `s_m` set to the lap length.
    pub traj: Vec<[f64; 7]>,
    pub bound1: Vec<P2>,
    pub bound2: Vec<P2>,
    pub est_lap_time: f64,
    /// What the original prints as warnings.
    pub warnings: Vec<String>,
    pub iqp_iterations: Vec<tph::IqpIteration>,
    pub alpha: Vec<f64>,
    pub kappa: Vec<f64>,
    pub el_lengths: Vec<f64>,
    pub vx: Vec<f64>,
    pub timings: OptimizerTimings,
}

/// `trajectory_optimizer`, from the point after `prep_track`: the planner calls the original three times
/// with the same track file, and this keeps the one `prep_track` result.
pub fn trajectory_optimizer(
    prepared: &PreparedTrack,
    cfg: &VehicleConfig,
    curv_opt_type: CurvOptType,
    safety_width: f64,
) -> Result<Trajectory, OptimizerError> {
    trajectory_optimizer_with(prepared, cfg, curv_opt_type, safety_width, false)
}

/// `trajectory_optimizer` with `fix_tph_objective`, see [`tph::opt_min_curv_with`].
pub fn trajectory_optimizer_with(
    prepared: &PreparedTrack,
    cfg: &VehicleConfig,
    curv_opt_type: CurvOptType,
    safety_width: f64,
    fix_tph_objective: bool,
) -> Result<Trajectory, OptimizerError> {
    let mut timings = OptimizerTimings::default();
    let t0 = Instant::now();
    let mut reftrack = prepared.reftrack.clone();
    let mut normvec = prepared.normvec.clone();
    let mut iqp_iterations = Vec::new();
    let alpha_opt = match curv_opt_type {
        CurvOptType::MincurvIqp => {
            let r = tph::iqp_handler_with(
                &prepared.reftrack,
                &prepared.normvec,
                &prepared.system,
                cfg.veh_params.curvlim,
                safety_width,
                cfg.stepsize_opts.stepsize_reg,
                cfg.optim_opts_mincurv.iqp_iters_min,
                cfg.optim_opts_mincurv.iqp_curverror_allowed,
                fix_tph_objective,
            )?;
            reftrack = r.reftrack;
            normvec = r.normvec;
            iqp_iterations = r.iterations;
            r.alpha
        }
        CurvOptType::ShortestPath => {
            let a = tph::opt_shortest_path(&reftrack, &normvec, safety_width)?;
            moving_average_closed(&a, 3)
        }
    };
    timings.optimization_s = t0.elapsed().as_secs_f64();

    let t1 = Instant::now();
    let refline: Vec<P2> = reftrack.iter().map(|p| [p[0], p[1]]).collect();
    let rl = tph::create_raceline(
        &refline,
        &normvec,
        &alpha_opt,
        cfg.stepsize_opts.stepsize_interp_after_opt,
    )?;
    let (psi, kappa) = tph::calc_head_curv_an(
        &rl.coeffs_x,
        &rl.coeffs_y,
        &rl.interp.spline_inds,
        &rl.interp.t_values,
    );
    timings.raceline_s = t1.elapsed().as_secs_f64();

    let t2 = Instant::now();
    let vx = calc_vel_profile(&VelInput {
        gg: GgSource::Ggv(&cfg.ggv),
        ax_max_machines: &cfg.ax_max_machines,
        b_ax_max_machines: &cfg.b_ax_max_machines,
        kappa: &kappa,
        el_lengths: &rl.el_lengths,
        closed: true,
        drag_coeff: cfg.veh_params.dragcoeff,
        m_veh: cfg.veh_params.mass,
        v_max: Some(cfg.veh_params.v_max),
        dyn_model_exp: cfg.vel_calc_opts.dyn_model_exp,
        mu: None,
        v_start: None,
        v_end: None,
        filt_window: cfg.vel_calc_opts.vel_profile_conv_filt_window,
    })?;
    let mut vx_cl = vx.clone();
    vx_cl.push(vx[0]);
    let ax = tph::calc_ax_profile(&vx_cl, &rl.el_lengths);
    let t_profile = tph::calc_t_profile(&vx, &ax, &rl.el_lengths).ok_or(OptimizerError::LapTime)?;
    timings.velocity_s = t2.elapsed().as_secs_f64();

    let n = vx.len();
    let mut traj: Vec<[f64; 7]> = (0..n)
        .map(|i| {
            [
                rl.interp.dists[i],
                rl.interp.path[i][0],
                rl.interp.path[i][1],
                psi[i],
                kappa[i],
                vx[i],
                ax[i],
            ]
        })
        .collect();
    let mut closing = traj[0];
    closing[0] = rl.spline_lengths.iter().sum();

    let t3 = Instant::now();
    let (bound1, bound2, warnings) = check_traj(&reftrack, &normvec, &traj, cfg);
    timings.check_s = t3.elapsed().as_secs_f64();
    traj.push(closing);

    Ok(Trajectory {
        traj,
        bound1,
        bound2,
        est_lap_time: t_profile[t_profile.len() - 1],
        warnings,
        iqp_iterations,
        alpha: alpha_opt,
        kappa,
        el_lengths: rl.el_lengths,
        vx,
        timings,
    })
}

/// The window average `trajectory_optimizer` applies to the shortest-path solution: `half_window` on each
/// side, wrapping around. Done with `np.convolve(..., 'valid') / window`.
pub fn moving_average_closed(a: &[f64], half_window: usize) -> Vec<f64> {
    let n = a.len();
    let window = 2 * half_window + 1;
    let mut tmp = Vec::with_capacity(n + 2 * half_window);
    tmp.extend_from_slice(&a[n - half_window..]);
    tmp.extend_from_slice(a);
    tmp.extend_from_slice(&a[..half_window]);
    tmp.windows(window)
        .map(|w| w.iter().rev().sum::<f64>() / window as f64)
        .collect()
}

/// `helper_funcs_glob.check_traj`. Returns the bounds and the warnings it prints.
///
/// The `[0]` after each `interp_track` call in the original keeps only the first bound point, so the
/// reported minimum distance is measured against two points; this is preserved, and the message is advisory.
fn check_traj(
    reftrack: &[Track],
    normvec: &[P2],
    traj: &[[f64; 7]],
    cfg: &VehicleConfig,
) -> (Vec<P2>, Vec<P2>, Vec<String>) {
    let bound_r: Vec<P2> = reftrack
        .iter()
        .zip(normvec)
        .map(|(p, n)| [p[0] + n[0] * p[2], p[1] + n[1] * p[2]])
        .collect();
    let bound_l: Vec<P2> = reftrack
        .iter()
        .zip(normvec)
        .map(|(p, n)| [p[0] - n[0] * p[3], p[1] - n[1] * p[3]])
        .collect();
    let mut warnings = Vec::new();
    let veh = cfg.veh_params;

    // calc_min_bound_dists against the single interpolated point of each bound.
    let first_r = tph::interp_points(&bound_r, 1.0)[0];
    let first_l = tph::interp_points(&bound_l, 1.0)[0];
    let (w2, l2) = (veh.width / 2.0, veh.length / 2.0);
    let mut min_dist = f64::INFINITY;
    for row in traj {
        let (s, c) = row[3].sin_cos();
        for (ex, ey) in [(-w2, l2), (w2, l2), (-w2, -l2), (w2, -l2)] {
            let (px, py) = (row[1] + c * ex - s * ey, row[2] + s * ex + c * ey);
            for b in [first_r, first_l] {
                let d = ((b[0] - px).powi(2) + (b[1] - py).powi(2)).sqrt();
                if d < min_dist {
                    min_dist = d;
                }
            }
        }
    }
    if min_dist < 1.0 {
        warnings.push(format!(
            "WARNING: Minimum distance to boundaries is estimated to {min_dist:.2}m. Keep in mind that the distance can also lie on the outside of the track!"
        ));
    }

    let kappa_abs: Vec<f64> = traj.iter().map(|r| r[4].abs()).collect();
    let max_kappa = amax(&kappa_abs);
    if max_kappa > veh.curvlim {
        warnings.push(format!(
            "WARNING: Curvature limit is exceeded: {max_kappa:.3}rad/m"
        ));
    }

    let ggv_ax_max = amax(&cfg.ggv.iter().map(|r| r[1]).collect::<Vec<_>>());
    let ggv_ay_max = amax(&cfg.ggv.iter().map(|r| r[2]).collect::<Vec<_>>());
    let ggv_any_max = ggv_ax_max.max(ggv_ay_max);
    let ay: Vec<f64> = traj
        .iter()
        .map(|r| {
            let radius = if r[4] != 0.0 {
                (1.0 / r[4]).abs()
            } else {
                f64::INFINITY
            };
            r[5] * r[5] / radius
        })
        .collect();
    let ax_wo_drag: Vec<f64> = traj
        .iter()
        .map(|r| r[6] + r[5] * r[5] * veh.dragcoeff / veh.mass)
        .collect();
    if ay.iter().any(|&v| v > ggv_ay_max + 0.1) {
        warnings.push(format!(
            "WARNING: Lateral ggv acceleration limit is exceeded: {:.2}m/s2",
            amax(&ay)
        ));
    }
    if ax_wo_drag.iter().any(|&v| v > ggv_ax_max + 0.1) {
        warnings.push(format!(
            "WARNING: Longitudinal ggv acceleration limit (positive) is exceeded: {:.2}m/s2",
            amax(&ax_wo_drag)
        ));
    }
    if ax_wo_drag.iter().any(|&v| v < -ggv_ax_max - 0.1) {
        warnings.push(format!(
            "WARNING: Longitudinal ggv acceleration limit (negative) is exceeded: {:.2}m/s2",
            amin(&ax_wo_drag)
        ));
    }
    let a_tot: Vec<f64> = ax_wo_drag
        .iter()
        .zip(&ay)
        .map(|(a, b)| (a * a + b * b).sqrt())
        .collect();
    if a_tot.iter().any(|&v| v > ggv_any_max + 0.1) {
        warnings.push(format!(
            "WARNING: Total ggv acceleration limit is exceeded: {:.2}m/s2",
            amax(&a_tot)
        ));
    }
    let machines_max = amax(&cfg.ax_max_machines.iter().map(|r| r[1]).collect::<Vec<_>>());
    if ax_wo_drag.iter().any(|&v| v > machines_max + 0.1) {
        warnings.push(format!(
            "WARNING: Longitudinal acceleration machine limits are exceeded: {:.2}m/s2",
            amax(&ax_wo_drag)
        ));
    }
    if traj.iter().any(|r| r[5] > veh.v_max + 0.1) {
        let vs: Vec<f64> = traj.iter().map(|r| r[5]).collect();
        warnings.push(format!(
            "WARNING: Maximum velocity of final trajectory exceeds the maximal velocity of the vehicle: {:.2}m/s!",
            amax(&vs)
        ));
    }
    (bound_r, bound_l, warnings)
}
