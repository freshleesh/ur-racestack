//! The seam to `vel_planner`, and its implementation by `unicorn_globalplan::vel_planner`.

use std::path::Path;
use unicorn_globalplan::config::{ConfigError, VehicleConfig};
use unicorn_globalplan::vel_planner::{calc_vel_profile, GgSource, VelInput};

/// One `calc_vel_profile` call as `StateMachine.update_velocity` makes it. An implementation holds
/// what the original passes unchanged on every call and loads from `stack_master/config/<version>/`:
/// `ggv`, `ax_max_machines`, `b_ax_max_machines` (`veh_dyn_info/*.csv`), and from
/// `racecar_f110.ini` `dragcoeff`, `mass`, `v_max`, `vel_profile_conv_filt_window` and
/// `dyn_model_exp`. The call is always `closed=False`.
#[derive(Debug, Clone, Copy)]
pub struct VelProfileRequest<'a> {
    pub kappa: &'a [f64],
    pub el_lengths: &'a [f64],
    pub v_start: f64,
    pub v_end: f64,
    /// Multiplies column 1 of both `ax_max_machines` and `b_ax_max_machines`.
    pub safety_factor: f64,
}

#[derive(Debug, thiserror::Error)]
#[error("velocity planner failed: {0}")]
pub struct VelPlanError(pub String);

pub trait VelocityPlanner: Send {
    /// Writes one speed per entry of `kappa` to `out` (cleared by the caller).
    fn calc_vel_profile(
        &mut self,
        req: &VelProfileRequest,
        out: &mut Vec<f64>,
    ) -> Result<(), VelPlanError>;
}

/// [`VelocityPlanner`] over `unicorn_globalplan`, with the arguments of `update_velocity`.
#[derive(Debug, Clone)]
pub struct GlobalplanVelocity {
    ggv: Vec<[f64; 3]>,
    ax_max_machines: Vec<[f64; 2]>,
    b_ax_max_machines: Vec<[f64; 2]>,
    drag_coeff: f64,
    m_veh: f64,
    v_max: f64,
    dyn_model_exp: f64,
    filt_window: Option<usize>,
    // Reused scaled copies of the machine limits.
    ax_scaled: Vec<[f64; 2]>,
    b_ax_scaled: Vec<[f64; 2]>,
}

impl GlobalplanVelocity {
    pub fn new(config: &VehicleConfig) -> Self {
        Self {
            ggv: config.ggv.clone(),
            ax_max_machines: config.ax_max_machines.clone(),
            b_ax_max_machines: config.b_ax_max_machines.clone(),
            drag_coeff: config.veh_params.dragcoeff,
            m_veh: config.veh_params.mass,
            v_max: config.veh_params.v_max,
            dyn_model_exp: config.vel_calc_opts.dyn_model_exp,
            filt_window: config.vel_calc_opts.vel_profile_conv_filt_window,
            ax_scaled: Vec::new(),
            b_ax_scaled: Vec::new(),
        }
    }

    /// Loads `racecar_f110.ini` and `veh_dyn_info/` from `stack_master/config/<racecar_version>`.
    pub fn load(config_dir: &Path) -> Result<Self, ConfigError> {
        Ok(Self::new(&VehicleConfig::load(config_dir)?))
    }
}

fn scale_column(from: &[[f64; 2]], factor: f64, to: &mut Vec<[f64; 2]>) {
    to.clear();
    to.extend(from.iter().map(|r| [r[0], r[1] * factor]));
}

impl VelocityPlanner for GlobalplanVelocity {
    fn calc_vel_profile(
        &mut self,
        req: &VelProfileRequest,
        out: &mut Vec<f64>,
    ) -> Result<(), VelPlanError> {
        scale_column(
            &self.ax_max_machines,
            req.safety_factor,
            &mut self.ax_scaled,
        );
        scale_column(
            &self.b_ax_max_machines,
            req.safety_factor,
            &mut self.b_ax_scaled,
        );
        let profile = calc_vel_profile(&VelInput {
            gg: GgSource::Ggv(&self.ggv),
            ax_max_machines: &self.ax_scaled,
            b_ax_max_machines: &self.b_ax_scaled,
            kappa: req.kappa,
            el_lengths: req.el_lengths,
            closed: false,
            drag_coeff: self.drag_coeff,
            m_veh: self.m_veh,
            v_max: Some(self.v_max),
            dyn_model_exp: self.dyn_model_exp,
            mu: None,
            v_start: Some(req.v_start),
            v_end: Some(req.v_end),
            filt_window: self.filt_window,
        })
        .map_err(|e| VelPlanError(e.to_string()))?;
        out.extend_from_slice(&profile);
        Ok(())
    }
}
