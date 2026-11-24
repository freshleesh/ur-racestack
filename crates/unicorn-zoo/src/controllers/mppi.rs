//! Model Predictive Path Integral control.
//!
//! Sources: G. Williams, P. Drews, B. Goldfain, J. M. Rehg, E. A. Theodorou,
//! "Aggressive Driving with Model Predictive Path Integral Control", ICRA 2016; and
//! G. Williams et al., "Information Theoretic MPC for Model-Based Reinforcement
//! Learning", ICRA 2017. This is a fresh implementation of the sampling-based update
//! from those papers:
//!
//! 1. sample `K` perturbations `eps_k` of the nominal control sequence `u` (horizon `T`),
//! 2. roll each `u + eps_k` through a vehicle model and score it with a state cost `S_k`
//!    plus (optionally) the information-theoretic control cost
//!    `gamma * lambda * sum_t u_t^T Sigma^-1 eps_kt`, here on steering only,
//! 3. weight `w_k = exp(-(S_k - min S) / lambda)` and update `u += sum w_k eps_k / sum w_k`,
//! 4. apply `u_0`, shift `u` forward in time and warm-start the next tick.
//!
//! The overall structure (sample, roll out, weight, shift) is the same as in the
//! f1tenth `lab8_template` MPPI (MIT), which was read for structure only; no code was
//! taken from it.
//!
//! Model. Controls are the same `[steer, speed]` targets the simulator takes. Rollouts
//! apply `unicorn_sim::dynamics::pid` (target to steer rate and acceleration) and the
//! simulator's steering/acceleration constraints, then integrate either a kinematic
//! bicycle about the centre of gravity ([`MppiModel::Kinematic`], default) or the
//! simulator's single-track model ([`MppiModel::SingleTrack`], Euler sub-steps).
//!
//! Cost per step: squared lateral and heading error to the plan, squared speed error to
//! the plan speed, a soft track-boundary penalty from the plan's `d_left`/`d_right`, and
//! an obstacle penalty from an ego-centred occupancy grid built from the current scan
//! (inflated by the car's half width plus `obstacle_margin`). Hitting an occupied cell
//! ends the rollout and charges the penalty for every remaining step.
//!
//! Determinism: the noise is drawn sequentially from a ChaCha8 stream seeded with
//! `(run seed, tick)`; rollouts are evaluated in parallel with rayon and reduced in
//! sample order, so results do not depend on the thread count.

use crate::obs::{Obs, SlotCtx};
use crate::slots::{Controller, Diagnostics, LocalPlan};
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, StandardNormal};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use unicorn_core::math::wrap_angle;
use unicorn_core::msgs::AckermannCmd;
use unicorn_core::Wpnt;
use unicorn_sim::dynamics::{accl_constraints, pid, steering_constraint, vehicle_dynamics_st};
use unicorn_sim::VehicleParams;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum MppiModel {
    #[default]
    Kinematic,
    SingleTrack,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MppiParams {
    pub samples: usize,
    pub horizon: usize,
    /// Model time step [s].
    pub dt: f64,
    /// Temperature `lambda`.
    pub lambda: f64,
    /// Weight of the information-theoretic control cost `gamma * lambda * u^T Sigma^-1 eps`,
    /// applied to the steering channel only. `0` turns it off.
    pub gamma: f64,
    pub sigma_steer: f64,
    pub sigma_speed: f64,
    pub w_lat: f64,
    pub w_heading: f64,
    pub w_speed: f64,
    pub w_steer_rate: f64,
    pub w_boundary: f64,
    pub w_obstacle: f64,
    /// Friction proxy for the kinematic model: `v^2 tan(steer) / L` above this [m/s^2]
    /// is penalised with `w_lat_acc * excess^2`.
    pub a_lat_max: f64,
    pub w_lat_acc: f64,
    /// Extra clearance [m] on top of the car's half width for boundary and obstacle cost.
    pub obstacle_margin: f64,
    pub use_scan: bool,
    /// Occupancy grid half size [m] and resolution [m].
    pub grid_half: f64,
    pub grid_res: f64,
    pub speed_scale: f64,
    /// Upper bound on sampled speed, as a multiple of the plan's maximum speed.
    pub speed_cap: f64,
    pub model: MppiModel,
    /// Sub-steps per model step for [`MppiModel::SingleTrack`].
    pub st_substeps: usize,
    pub parallel: bool,
    /// Smooth the weighted update along the horizon with a 5-point quadratic
    /// Savitzky-Golay filter before adding it to the nominal sequence.
    pub smooth_update: bool,
}

impl Default for MppiParams {
    /// Stage 1 tuned λ, the friction proxy and `w_speed` on map f (seeds 0-7). Stage 2
    /// lowered `w_lat` from 8 to 4 on held-out data (seeds 1000-1004 on f, map_test and
    /// Spielberg; `zoo/tune_stage2.sh`); see `docs/zoo/STAGE2.md`.
    fn default() -> Self {
        Self {
            samples: 512,
            horizon: 30,
            dt: 0.04,
            lambda: 20.0,
            gamma: 0.0,
            sigma_steer: 0.12,
            sigma_speed: 0.8,
            w_lat: 4.0,
            w_heading: 2.0,
            w_speed: 3.0,
            w_steer_rate: 20.0,
            w_boundary: 300.0,
            w_obstacle: 2000.0,
            a_lat_max: 8.0,
            w_lat_acc: 5.0,
            obstacle_margin: 0.08,
            use_scan: true,
            grid_half: 8.0,
            grid_res: 0.05,
            speed_scale: 1.0,
            speed_cap: 1.15,
            model: MppiModel::Kinematic,
            st_substeps: 4,
            parallel: true,
            smooth_update: true,
        }
    }
}

/// Model state `[x, y, steer, v, yaw, yaw_rate, slip]`, the simulator's layout.
type St = [f64; 7];

/// Ego-centred occupancy grid in the map frame.
#[derive(Debug, Clone, Default)]
struct Grid {
    cx: f64,
    cy: f64,
    half: f64,
    res: f64,
    n: usize,
    occ: Vec<bool>,
}

impl Grid {
    fn rebuild(&mut self, half: f64, res: f64) {
        self.half = half;
        self.res = res;
        self.n = ((2.0 * half / res).ceil() as usize).max(1);
        self.occ.clear();
        self.occ.resize(self.n * self.n, false);
    }

    #[inline]
    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let i = ((x - self.cx + self.half) / self.res).floor();
        let j = ((y - self.cy + self.half) / self.res).floor();
        if i < 0.0 || j < 0.0 || i >= self.n as f64 || j >= self.n as f64 {
            None
        } else {
            Some(j as usize * self.n + i as usize)
        }
    }

    #[inline]
    fn occupied(&self, x: f64, y: f64) -> bool {
        self.cell(x, y).is_some_and(|c| self.occ[c])
    }

    fn stamp(&mut self, x: f64, y: f64, r: f64) {
        let k = (r / self.res).ceil() as i64;
        let ci = ((x - self.cx + self.half) / self.res).floor() as i64;
        let cj = ((y - self.cy + self.half) / self.res).floor() as i64;
        let n = self.n as i64;
        let r2 = (r / self.res + 0.5).powi(2);
        for dj in -k..=k {
            for di in -k..=k {
                let (i, j) = (ci + di, cj + dj);
                if i >= 0 && j >= 0 && i < n && j < n && ((di * di + dj * dj) as f64) <= r2 {
                    self.occ[(j * n + i) as usize] = true;
                }
            }
        }
    }
}

pub struct Mppi {
    pub params: MppiParams,
    vehicle: VehicleParams,
    seed: u64,
    tick: u64,
    ctrl_dt: f64,
    shift_acc: f64,
    /// Nominal sequence, `[steer, speed]` per step.
    u: Vec<[f64; 2]>,
    eps: Vec<[f64; 2]>,
    costs: Vec<f64>,
    weights: Vec<f64>,
    grid: Grid,
    last_steer_cmd: f64,
    last_min_cost: f64,
    last_ess: f64,
    predicted: Vec<[f64; 2]>,
    failures: u32,
    laser_x: f64,
    plan_buf: Vec<Wpnt>,
    zero_eps: Vec<[f64; 2]>,
    delta: Vec<[f64; 2]>,
    delta_s: Vec<[f64; 2]>,
}

/// 5-point quadratic Savitzky-Golay smoothing, `(-3, 12, 17, 12, -3) / 35`, with the
/// ends padded by repeating the edge value.
fn savgol5(x: &[[f64; 2]], out: &mut Vec<[f64; 2]>) {
    const C: [f64; 5] = [-3.0, 12.0, 17.0, 12.0, -3.0];
    let n = x.len();
    out.clear();
    out.extend((0..n as isize).map(|i| {
        let mut acc = [0.0, 0.0];
        for (k, c) in C.iter().enumerate() {
            let j = (i + k as isize - 2).clamp(0, n as isize - 1) as usize;
            acc[0] += c * x[j][0];
            acc[1] += c * x[j][1];
        }
        [acc[0] / 35.0, acc[1] / 35.0]
    }));
}

impl Mppi {
    pub fn new(params: MppiParams) -> Self {
        Self {
            params,
            vehicle: VehicleParams::default(),
            seed: 0,
            tick: 0,
            ctrl_dt: 0.02,
            shift_acc: 0.0,
            u: Vec::new(),
            eps: Vec::new(),
            costs: Vec::new(),
            weights: Vec::new(),
            grid: Grid::default(),
            last_steer_cmd: 0.0,
            last_min_cost: 0.0,
            last_ess: 0.0,
            predicted: Vec::new(),
            failures: 0,
            laser_x: 0.27,
            plan_buf: Vec::new(),
            zero_eps: Vec::new(),
            delta: Vec::new(),
            delta_s: Vec::new(),
        }
    }

    /// Effective sample size `1 / sum(w^2)` of the last update (normalised weights).
    pub fn effective_sample_size(&self) -> f64 {
        self.last_ess
    }

    pub fn nominal(&self) -> &[[f64; 2]] {
        &self.u
    }

    fn build_grid(&mut self, obs: &Obs, laser_x: f64) {
        let p = self.params;
        self.grid.rebuild(p.grid_half, p.grid_res);
        let o = obs.odom;
        self.grid.cx = o.x;
        self.grid.cy = o.y;
        if !p.use_scan {
            return;
        }
        let r_inf = self.vehicle.width / 2.0 + p.obstacle_margin;
        let (s, c) = o.yaw.sin_cos();
        let (lx, ly) = (o.x + laser_x * c, o.y + laser_x * s);
        let sc = obs.scan;
        let max_r = p.grid_half.min(if sc.range_max > 0.0 {
            sc.range_max
        } else {
            f64::INFINITY
        });
        for (i, &r) in sc.ranges.iter().enumerate() {
            if !r.is_finite() || r <= sc.range_min.max(0.02) || r >= max_r {
                continue;
            }
            let a = o.yaw + sc.angle_min + i as f64 * sc.angle_increment;
            self.grid.stamp(lx + r * a.cos(), ly + r * a.sin(), r_inf);
        }
    }
}

/// One rollout's cost. `plan` holds the reference ahead of the car.
#[allow(clippy::too_many_arguments)]
fn rollout(
    x0: &St,
    u: &[[f64; 2]],
    eps: &[[f64; 2]],
    plan: &[Wpnt],
    grid: &Grid,
    veh: &VehicleParams,
    p: &MppiParams,
    v_cap: f64,
    steer0: f64,
    mut traj: Option<&mut Vec<[f64; 2]>>,
) -> f64 {
    let mut x = *x0;
    let mut j = 0usize;
    let mut cost = 0.0;
    let mut prev_steer = steer0;
    let r_body = veh.width / 2.0 + p.obstacle_margin;
    let front = veh.length / 2.0 - veh.width / 2.0;
    let inv_s2 = 1.0 / (p.sigma_steer * p.sigma_steer);
    let t_len = u.len();
    let wb = veh.lf + veh.lr;
    let (sy0, cy0) = x0[4].sin_cos();
    // If the car already touches an inflated cell, ending the rollout on contact would
    // give every sample the same cost and freeze the car. Charge per occupied step then,
    // so samples that leave the cell sooner win.
    let start_blocked =
        grid.occupied(x0[0], x0[1]) || grid.occupied(x0[0] + front * cy0, x0[1] + front * sy0);
    for t in 0..t_len {
        let steer = (u[t][0] + eps[t][0]).clamp(veh.s_min, veh.s_max);
        let speed = (u[t][1] + eps[t][1]).clamp(0.0, v_cap);
        let de0 = steer - u[t][0];
        // Control cost on steering only: on the speed channel it would penalise the
        // speed target itself and pull the car towards standstill.
        cost += p.gamma * p.lambda * u[t][0] * de0 * inv_s2;
        let ds = steer - prev_steer;
        cost += p.w_steer_rate * ds * ds;
        prev_steer = steer;

        step_model(&mut x, steer, speed, veh, p);
        if let Some(tr) = traj.as_deref_mut() {
            tr.push([x[0], x[1]]);
        }

        // Advance the reference index monotonically.
        while j + 1 < plan.len() {
            let (a, b) = (&plan[j], &plan[j + 1]);
            let da = (a.x_m - x[0]).powi(2) + (a.y_m - x[1]).powi(2);
            let db = (b.x_m - x[0]).powi(2) + (b.y_m - x[1]).powi(2);
            if db <= da {
                j += 1;
            } else {
                break;
            }
        }
        let w = &plan[j];
        let (sp, cp) = w.psi_rad.sin_cos();
        let lat = -(x[0] - w.x_m) * sp + (x[1] - w.y_m) * cp;
        let head = wrap_angle(x[4] - w.psi_rad);
        let dv = x[3] - w.vx_mps;
        cost += p.w_lat * lat * lat + p.w_heading * head * head + p.w_speed * dv * dv;
        if w.d_left > 0.0 && w.d_right > 0.0 {
            let over = (lat - (w.d_left - r_body)).max(-(lat + (w.d_right - r_body)));
            if over > 0.0 {
                cost += p.w_boundary * (1.0 + over * 10.0);
            }
        }
        let a_lat = (x[3] * x[3] * x[2].tan() / wb).abs();
        if a_lat > p.a_lat_max {
            let e = a_lat - p.a_lat_max;
            cost += p.w_lat_acc * e * e;
        }
        let (sy, cy) = x[4].sin_cos();
        if grid.occupied(x[0], x[1]) || grid.occupied(x[0] + front * cy, x[1] + front * sy) {
            if start_blocked {
                cost += p.w_obstacle;
            } else {
                cost += p.w_obstacle * (t_len - t) as f64;
                break;
            }
        }
    }
    cost
}

#[inline]
fn step_model(x: &mut St, steer: f64, speed: f64, veh: &VehicleParams, p: &MppiParams) {
    match p.model {
        MppiModel::Kinematic => {
            let (accl, _) = pid(speed, steer, x[3], x[2], veh);
            let a = accl_constraints(x[3], accl, veh);
            let h = p.dt;
            // The simulator's steering servo is bang-bang at `sv_max` but runs at 100 Hz,
            // so it settles on the target. Over one long model step, move at most
            // `sv_max * h` towards the target instead of overshooting it.
            let max_step = steering_constraint(x[2], veh.sv_max, veh).abs() * h;
            let sv = (steer - x[2]).clamp(-max_step, max_step) / h;
            let wb = veh.lf + veh.lr;
            let beta = (veh.lr / wb * x[2].tan()).atan();
            x[0] += h * x[3] * (x[4] + beta).cos();
            x[1] += h * x[3] * (x[4] + beta).sin();
            x[4] += h * x[3] * beta.cos() * x[2].tan() / wb;
            x[2] = (x[2] + h * sv).clamp(veh.s_min, veh.s_max);
            x[3] = (x[3] + h * a).max(0.0);
            x[5] = 0.0;
            x[6] = beta;
        }
        MppiModel::SingleTrack => {
            let n = p.st_substeps.max(1);
            let h = p.dt / n as f64;
            for _ in 0..n {
                let (accl, sv) = pid(speed, steer, x[3], x[2], veh);
                let d = vehicle_dynamics_st(x, [sv, accl], veh);
                for i in 0..7 {
                    x[i] += h * d[i];
                }
            }
        }
    }
}

impl Controller for Mppi {
    fn name(&self) -> &'static str {
        match self.params.model {
            MppiModel::Kinematic => "mppi",
            MppiModel::SingleTrack => "mppi_st",
        }
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.vehicle = *ctx.vehicle;
        self.seed = ctx.seed;
        self.ctrl_dt = ctx.dt;
        self.tick = 0;
        self.shift_acc = 0.0;
        let p = self.params;
        self.u.clear();
        self.u.resize(p.horizon.max(1), [0.0, 0.0]);
        self.eps.clear();
        self.eps
            .resize(p.samples.max(1) * p.horizon.max(1), [0.0, 0.0]);
        self.costs.clear();
        self.costs.resize(p.samples.max(1), 0.0);
        self.weights.clear();
        self.weights.resize(p.samples.max(1), 0.0);
        self.zero_eps.clear();
        self.zero_eps.resize(p.horizon.max(1), [0.0, 0.0]);
        self.laser_x = ctx.laser_x;
        self.last_steer_cmd = 0.0;
        self.failures = 0;
        self.predicted.clear();
    }

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let p = self.params;
        let (k, t_len) = (self.costs.len(), self.u.len());
        if plan.wpnts.len() < 2 || k == 0 {
            return AckermannCmd::default();
        }
        let v_max_plan = plan
            .wpnts
            .iter()
            .fold(0.0f64, |m, w| m.max(w.vx_mps * p.speed_scale));
        let v_cap = (v_max_plan * p.speed_cap).max(0.5);

        // Warm start on the first tick: straight ahead at the plan speed.
        if self.tick == 0 {
            let v0 = plan.wpnts[0].vx_mps * p.speed_scale;
            self.u.fill([0.0, v0]);
        }

        self.build_grid(obs, self.laser_x);
        let o = obs.odom;
        let v = o.vx.hypot(o.vy);
        let beta = if v > 0.1 { o.vy.atan2(o.vx) } else { 0.0 };
        let x0: St = [o.x, o.y, obs.steer, v, o.yaw, o.yaw_rate, beta];

        // Sequential noise for determinism.
        let mut rng = ChaCha8Rng::seed_from_u64(
            self.seed
                .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                .wrapping_add(self.tick),
        );
        for e in self.eps.iter_mut() {
            let a: f64 = StandardNormal.sample(&mut rng);
            let b: f64 = StandardNormal.sample(&mut rng);
            *e = [a * p.sigma_steer, b * p.sigma_speed];
        }
        // Sample 0 is the unperturbed nominal sequence.
        for e in &mut self.eps[..t_len] {
            *e = [0.0, 0.0];
        }

        self.plan_buf.clear();
        self.plan_buf.extend(plan.wpnts.iter().map(|w| Wpnt {
            vx_mps: w.vx_mps * p.speed_scale,
            ..*w
        }));
        let plan_w: &[Wpnt] = &self.plan_buf;

        let (u, eps, grid, veh) = (&self.u, &self.eps, &self.grid, &self.vehicle);
        let steer0 = self.last_steer_cmd;
        let eval = |(i, c): (usize, &mut f64)| {
            *c = rollout(
                &x0,
                u,
                &eps[i * t_len..(i + 1) * t_len],
                plan_w,
                grid,
                veh,
                &p,
                v_cap,
                steer0,
                None,
            );
        };
        if p.parallel {
            self.costs.par_iter_mut().enumerate().for_each(eval);
        } else {
            self.costs.iter_mut().enumerate().for_each(eval);
        }

        let min = self.costs.iter().cloned().fold(f64::INFINITY, f64::min);
        if !min.is_finite() {
            self.failures += 1;
        }
        let mut sum = 0.0;
        for (w, &c) in self.weights.iter_mut().zip(&self.costs) {
            *w = if c.is_finite() {
                (-(c - min) / p.lambda.max(1e-9)).exp()
            } else {
                0.0
            };
            sum += *w;
        }
        if sum > 0.0 && sum.is_finite() {
            let mut ess = 0.0;
            for w in &mut self.weights {
                *w /= sum;
                ess += *w * *w;
            }
            self.last_ess = if ess > 0.0 { 1.0 / ess } else { 0.0 };
            self.delta.clear();
            self.delta.resize(t_len, [0.0, 0.0]);
            for (i, &w) in self.weights.iter().enumerate() {
                if w > 1e-12 {
                    for (d, e) in self
                        .delta
                        .iter_mut()
                        .zip(&self.eps[i * t_len..(i + 1) * t_len])
                    {
                        d[0] += w * e[0];
                        d[1] += w * e[1];
                    }
                }
            }
            if p.smooth_update {
                savgol5(&self.delta, &mut self.delta_s);
            } else {
                self.delta_s.clone_from(&self.delta);
            }
            for (u, d) in self.u.iter_mut().zip(&self.delta_s) {
                u[0] = (u[0] + d[0]).clamp(veh.s_min, veh.s_max);
                u[1] = (u[1] + d[1]).clamp(0.0, v_cap);
            }
        } else {
            self.failures += 1;
        }
        self.last_min_cost = min;

        let cmd = self.u[0];
        self.last_steer_cmd = cmd[0];

        // Predicted nominal trajectory, for diagnostics.
        self.predicted.clear();
        let mut pred = std::mem::take(&mut self.predicted);
        rollout(
            &x0,
            &self.u,
            &self.zero_eps,
            plan_w,
            &self.grid,
            &self.vehicle,
            &p,
            v_cap,
            steer0,
            Some(&mut pred),
        );
        self.predicted = pred;

        // Shift in model time.
        self.shift_acc += self.ctrl_dt / p.dt;
        while self.shift_acc >= 1.0 {
            self.shift_acc -= 1.0;
            self.u.rotate_left(1);
            let last = t_len - 1;
            let tail_v = plan_w[plan_w.len() - 1].vx_mps;
            self.u[last] = [self.u[last.saturating_sub(1)][0], tail_v];
        }
        self.tick += 1;
        AckermannCmd {
            steering_angle: cmd[0],
            speed: cmd[1],
            ..Default::default()
        }
    }

    fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            iterations: 1,
            failures: self.failures,
            predicted: self.predicted.clone(),
            error: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn veh() -> VehicleParams {
        VehicleParams::default()
    }

    #[test]
    fn kinematic_model_goes_straight_and_turns_left_for_positive_steer() {
        let p = MppiParams::default();
        let mut x: St = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0];
        for _ in 0..10 {
            step_model(&mut x, 0.0, 3.0, &veh(), &p);
        }
        assert!((x[1]).abs() < 1e-12 && (x[0] - 1.2).abs() < 1e-9);
        let mut x: St = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0];
        for _ in 0..10 {
            step_model(&mut x, 0.3, 3.0, &veh(), &p);
        }
        assert!(x[1] > 0.0 && x[4] > 0.0);
    }

    #[test]
    fn steering_rate_is_limited_like_the_simulator() {
        let p = MppiParams::default();
        let mut x: St = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0];
        step_model(&mut x, 0.4, 3.0, &veh(), &p);
        assert!((x[2] - veh().sv_max * p.dt).abs() < 1e-12);
        // A small change is reached without overshoot.
        let mut x: St = [0.0, 0.0, 0.1, 3.0, 0.0, 0.0, 0.0];
        step_model(&mut x, 0.11, 3.0, &veh(), &p);
        assert!((x[2] - 0.11).abs() < 1e-12);
    }

    #[test]
    fn single_track_model_agrees_with_kinematic_at_low_speed() {
        let pk = MppiParams::default();
        let ps = MppiParams {
            model: MppiModel::SingleTrack,
            ..pk
        };
        let (mut a, mut b): (St, St) = ([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0], [0.0; 7]);
        b[3] = 1.0;
        for _ in 0..10 {
            step_model(&mut a, 0.1, 1.0, &veh(), &pk);
            step_model(&mut b, 0.1, 1.0, &veh(), &ps);
        }
        assert!((a[0] - b[0]).abs() < 0.05 && (a[1] - b[1]).abs() < 0.05);
    }

    #[test]
    fn savgol_preserves_quadratics_and_damps_alternation() {
        let x: Vec<[f64; 2]> = (0..9)
            .map(|i| [(i * i) as f64, if i % 2 == 0 { 1.0 } else { -1.0 }])
            .collect();
        let mut y = Vec::new();
        savgol5(&x, &mut y);
        for i in 2..7 {
            assert!((y[i][0] - x[i][0]).abs() < 1e-9);
            // (-3 - 12 + 17 - 12 - 3) / 35 = -13/35.
            assert!((y[i][1].abs() - 13.0 / 35.0).abs() < 1e-12);
        }
    }

    #[test]
    fn grid_marks_inflated_cells_only() {
        let mut g = Grid::default();
        g.rebuild(2.0, 0.1);
        g.stamp(1.0, 0.0, 0.2);
        assert!(g.occupied(1.0, 0.0) && g.occupied(1.15, 0.0));
        assert!(!g.occupied(1.5, 0.0) && !g.occupied(0.0, 0.0));
        assert!(!g.occupied(10.0, 10.0));
    }

    #[test]
    fn rollout_charges_an_obstacle_ahead() {
        let p = MppiParams::default();
        let plan: Vec<Wpnt> = (0..200)
            .map(|i| Wpnt {
                x_m: i as f64 * 0.1,
                vx_mps: 3.0,
                d_left: 1.0,
                d_right: 1.0,
                ..Default::default()
            })
            .collect();
        let mut g = Grid::default();
        g.rebuild(8.0, 0.05);
        let x0: St = [0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0];
        let u = vec![[0.0, 3.0]; p.horizon];
        let e = vec![[0.0, 0.0]; p.horizon];
        let free = rollout(&x0, &u, &e, &plan, &g, &veh(), &p, 5.0, 0.0, None);
        assert!(free < 1e-6, "{free}");
        g.stamp(2.0, 0.0, 0.2);
        let blocked = rollout(&x0, &u, &e, &plan, &g, &veh(), &p, 5.0, 0.0, None);
        assert!(blocked > p.w_obstacle);
    }

    #[test]
    fn rollouts_from_inside_an_inflated_cell_still_rank_escapes() {
        let p = MppiParams::default();
        let plan: Vec<Wpnt> = (0..200)
            .map(|i| Wpnt {
                x_m: i as f64 * 0.1,
                vx_mps: 2.0,
                ..Default::default()
            })
            .collect();
        let mut g = Grid::default();
        g.rebuild(8.0, 0.05);
        g.stamp(0.0, -0.15, 0.2); // wall cell right next to the car
        let x0: St = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
        let e = vec![[0.0, 0.0]; p.horizon];
        let stay = rollout(
            &x0,
            &vec![[0.0, 0.0]; p.horizon],
            &e,
            &plan,
            &g,
            &veh(),
            &p,
            5.0,
            0.0,
            None,
        );
        let go = rollout(
            &x0,
            &vec![[0.0, 2.0]; p.horizon],
            &e,
            &plan,
            &g,
            &veh(),
            &p,
            5.0,
            0.0,
            None,
        );
        assert!(go < stay, "go {go} stay {stay}");
    }
}
