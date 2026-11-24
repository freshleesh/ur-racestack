//! `VelocityPlanner` over `unicorn_globalplan::vel_planner`: the `calc_vel_profile` call that
//! `state_machine_node.py:1126` makes. No adapter existed in `unicorn-state-machine` when this was
//! written, so it lives here.

use std::path::Path;
use std::sync::{Arc, Mutex};
use unicorn_globalplan::config::{ConfigError, VehicleConfig};
use unicorn_globalplan::vel_planner::{calc_vel_profile, GgSource, VelError, VelInput};
use unicorn_state_machine::{VelPlanError, VelProfileRequest, VelocityPlanner};

/// Failures by `VelError` variant. `StateMachine` swallows a failed call and keeps the planner's
/// speeds, so this is the only place that can count them.
pub type VelErrorCounts = Arc<Mutex<std::collections::BTreeMap<String, u64>>>;

pub struct VelAdapter {
    cfg: VehicleConfig,
    ax: Vec<[f64; 2]>,
    bx: Vec<[f64; 2]>,
    errors: VelErrorCounts,
}

impl VelAdapter {
    /// `config_dir` is `stack_master/config/<racecar_version>`.
    pub fn load(config_dir: &Path, errors: VelErrorCounts) -> Result<Self, ConfigError> {
        let cfg = VehicleConfig::load(config_dir)?;
        Ok(Self {
            ax: cfg.ax_max_machines.clone(),
            bx: cfg.b_ax_max_machines.clone(),
            cfg,
            errors,
        })
    }
}

impl VelocityPlanner for VelAdapter {
    fn calc_vel_profile(
        &mut self,
        req: &VelProfileRequest,
        out: &mut Vec<f64>,
    ) -> Result<(), VelPlanError> {
        // Column 1 of both machine tables times the safety factor, as the original's copies.
        for (dst, src) in self.ax.iter_mut().zip(&self.cfg.ax_max_machines) {
            *dst = [src[0], src[1] * req.safety_factor];
        }
        for (dst, src) in self.bx.iter_mut().zip(&self.cfg.b_ax_max_machines) {
            *dst = [src[0], src[1] * req.safety_factor];
        }
        let input = VelInput {
            gg: GgSource::Ggv(&self.cfg.ggv),
            ax_max_machines: &self.ax,
            b_ax_max_machines: &self.bx,
            kappa: req.kappa,
            el_lengths: req.el_lengths,
            closed: false,
            drag_coeff: self.cfg.veh_params.dragcoeff,
            m_veh: self.cfg.veh_params.mass,
            v_max: Some(self.cfg.veh_params.v_max),
            dyn_model_exp: self.cfg.vel_calc_opts.dyn_model_exp,
            mu: None,
            v_start: Some(req.v_start),
            v_end: Some(req.v_end),
            filt_window: self.cfg.vel_calc_opts.vel_profile_conv_filt_window,
        };
        match calc_vel_profile(&input) {
            Ok(v) => {
                out.extend_from_slice(&v);
                Ok(())
            }
            Err(e) => {
                let kind = match &e {
                    VelError::Input(_) => "Input",
                    VelError::NegativeRadicand(_) => "NegativeRadicand",
                };
                if let Ok(mut m) = self.errors.lock() {
                    *m.entry(kind.to_string()).or_insert(0) += 1;
                }
                Err(VelPlanError(e.to_string()))
            }
        }
    }
}
