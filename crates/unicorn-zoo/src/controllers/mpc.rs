//! Kinematic linear time-varying MPC.
//!
//! Formulation: the kinematic bicycle model MPC of J. Kong, M. Pfeiffer, G. Schildbach,
//! F. Borrelli, "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control
//! Design", IEEE IV 2015, in the discretised, linearised-about-the-previous-solution form
//! taught in F1TENTH Lab 7 "Model Predictive Control" (MIT), which follows A. Sakai's
//! PythonRobotics "Model predictive speed and steering control" (MIT). Reimplemented; the
//! default weights are Lab 7's.
//!
//! State `z = [x, y, v, yaw]`, input `u = [a, steer]`, step `dt`, horizon `T`:
//!
//! ```text
//! min  Σ_{t=1..T-1} (z_t - r_t)ᵀ Q (z_t - r_t) + (z_T - r_T)ᵀ Qf (z_T - r_T)
//!      + Σ_t u_tᵀ R u_t + Σ_t (u_{t+1} - u_t)ᵀ Rd (u_{t+1} - u_t)
//! s.t. z_{t+1} = A_t z_t + B_t u_t + C_t      (kinematic bicycle, linearised at z̄_t, ū_t)
//!      z_0 = current state
//!      |a| ≤ a_max, |steer| ≤ s_max, |steer_{t+1} - steer_t| ≤ sv_max·dt, 0 ≤ v ≤ v_max
//! ```
//!
//! with `ẋ = v cos ψ, ẏ = v sin ψ, v̇ = a, ψ̇ = v tan δ / L`. The linearisation point is the
//! previous solution shifted by one step (the reference on the first tick), with one
//! re-linearisation per tick by default. The reference `r_t` samples the plan at the arc
//! length the plan's speed covers in `t·dt`; its yaw is unwrapped to the car's.
//!
//! **Obstacle-aware variant (`mpc_obs`).** With `track_constraints` and/or `obstacles`
//! set, linearised half-plane constraints are added on the predicted positions, all soft
//! (slack `s ≥ 0`, cost `rho1·s + rho2·s²`) so the QP stays feasible:
//!
//! - track: `-(d_right - m) ≤ n_tᵀ(p_t - r_t) ≤ d_left - m` with `n_t` the reference
//!   normal and `m` the car's half width plus `track_margin`. This is the convex,
//!   per-stage track constraint of A. Liniger, A. Domahidi, M. Morari, "Optimization-based
//!   autonomous racing of 1:43 scale RC cars", Optimal Control Applications and Methods
//!   36(5), 2015;
//! - obstacles: each obstacle is a disc (radius `size/2 + half width + obstacle_margin`)
//!   propagated at its tracked velocity; the non-convex `|p_t - c_t| ≥ R` is replaced by
//!   the half-plane through the disc boundary facing the linearisation point,
//!   `a_tᵀ(p_t - c_t) ≥ R` with `a_t = (p̄_t - c_t)/|p̄_t - c_t|`, which is the Convex
//!   Feasible Set linearisation of C. Liu, C.-Y. Lin, M. Tomizuka, "The Convex Feasible
//!   Set Algorithm for Real Time Optimization in Motion Planning", SIAM J. Control Optim.
//!   56(4), 2018. When `p̄_t` lies inside the disc, `a_t` is the reference normal towards
//!   the side with more room. The linearisation point is updated between `iterations`.
//!
//! Obstacles come from the detector slot (`obs.obstacles`) or from the scan (the nearest
//! scan endpoint to each predicted position, as a point obstacle).
//!
//! The QP is solved with Clarabel (Apache-2.0, `clarabel` on crates.io), an interior
//! point solver. Output: steering `u_0[1]`, speed target `v` of the predicted state
//! `speed_lead` steps ahead (the simulator takes a speed, not an acceleration).

use crate::obs::{Obs, SlotCtx};
use crate::slots::{Controller, Diagnostics, LocalPlan};
use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettingsBuilder, DefaultSolver, IPSolver, NonnegativeConeT, SolverStatus,
    SupportedConeT, ZeroConeT,
};
use serde::{Deserialize, Serialize};
use unicorn_core::math::wrap_angle;
use unicorn_core::msgs::AckermannCmd;
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MpcParams {
    pub horizon: usize,
    pub dt: f64,
    /// Diagonal of Q (and Qf) for `[x, y, v, yaw]`.
    pub q: [f64; 4],
    pub qf: [f64; 4],
    /// Diagonal of R and Rd for `[a, steer]`.
    pub r: [f64; 2],
    pub rd: [f64; 2],
    pub a_max: f64,
    pub speed_scale: f64,
    /// Upper speed bound as a multiple of the plan's top speed.
    pub v_cap: f64,
    pub speed_lead: usize,
    /// Linearise-and-solve passes per tick.
    pub iterations: usize,
    /// Track half-planes from the plan's `d_left`/`d_right` (obstacle-aware variant).
    pub track_constraints: bool,
    /// Obstacle half-planes: `none`, `detector` or `scan`.
    pub obstacles: ObstacleSource,
    pub track_margin: f64,
    pub obstacle_margin: f64,
    /// Obstacles are linearised only within this distance of the predicted position [m].
    pub obstacle_influence: f64,
    pub slack_rho1: f64,
    pub slack_rho2: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ObstacleSource {
    #[default]
    None,
    Detector,
    Scan,
}

/// `aᵀ p_t ≤ b` on the position of stage `t` (soft).
#[derive(Debug, Clone, Copy)]
struct PosCon {
    t: usize,
    a: [f64; 2],
    b: f64,
}

/// A disc obstacle with constant velocity.
#[derive(Debug, Clone, Copy)]
struct Disc {
    c: [f64; 2],
    v: [f64; 2],
    r: f64,
}

impl Default for MpcParams {
    /// Lab 7's Q = Qf = diag(13.5, 13.5, 5.5, 13) and horizon 8 × 0.1 s. R and Rd are
    /// diag(0.01, 10) instead of Lab 7's diag(0.01, 100): with 100 the car understeers
    /// into the wall on the narrow `map_test` (0/5 on the tuning seeds, 5/5 with 10;
    /// `docs/zoo/STAGE2.md`).
    fn default() -> Self {
        Self {
            horizon: 8,
            dt: 0.1,
            q: [13.5, 13.5, 5.5, 13.0],
            qf: [13.5, 13.5, 5.5, 13.0],
            r: [0.01, 10.0],
            rd: [0.01, 10.0],
            a_max: 5.0,
            speed_scale: 1.0,
            v_cap: 1.1,
            speed_lead: 2,
            iterations: 1,
            track_constraints: false,
            obstacles: ObstacleSource::None,
            track_margin: 0.1,
            obstacle_margin: 0.15,
            obstacle_influence: 1.5,
            slack_rho1: 1000.0,
            slack_rho2: 10000.0,
        }
    }
}

const NX: usize = 4;
const NU: usize = 2;

pub struct Mpc {
    pub params: MpcParams,
    wb: f64,
    s_max: f64,
    sv_max: f64,
    /// Previous solution: states `T+1`, inputs `T`.
    z_prev: Vec<[f64; NX]>,
    u_prev: Vec<[f64; NU]>,
    have_prev: bool,
    failures: u32,
    iterations: u32,
    predicted: Vec<[f64; 2]>,
    reference: Vec<[f64; NX]>,
    half_width: f64,
    laser_x: f64,
    /// Constraints active in the last solve, and the largest slack used.
    pub n_constraints: usize,
    pub max_slack: f64,
}

impl MpcParams {
    /// The obstacle-aware defaults: track constraints, detector obstacles, two passes,
    /// 0.35 m obstacle clearance (tuned on seeds 1000-1004, f / map_test / Spielberg;
    /// `docs/zoo/STAGE3.md`).
    pub fn obstacle_aware() -> Self {
        Self {
            track_constraints: true,
            obstacles: ObstacleSource::Detector,
            iterations: 2,
            obstacle_margin: 0.35,
            ..Self::default()
        }
    }

    fn constrained(&self) -> bool {
        self.track_constraints || self.obstacles != ObstacleSource::None
    }
}

/// Column-compressed matrix builder from triplets (duplicates summed).
struct Triplets {
    m: usize,
    n: usize,
    t: Vec<(usize, usize, f64)>,
}

impl Triplets {
    fn new(m: usize, n: usize) -> Self {
        Self {
            m,
            n,
            t: Vec::new(),
        }
    }
    fn add(&mut self, i: usize, j: usize, v: f64) {
        if v != 0.0 {
            self.t.push((i, j, v));
        }
    }
    fn csc(mut self) -> CscMatrix<f64> {
        self.t.sort_by_key(|a| (a.1, a.0));
        let mut colptr = vec![0usize; self.n + 1];
        let mut rowval = Vec::with_capacity(self.t.len());
        let mut nzval: Vec<f64> = Vec::with_capacity(self.t.len());
        let mut last: Option<(usize, usize)> = None;
        for (i, j, v) in self.t {
            if last == Some((i, j)) {
                *nzval.last_mut().expect("pushed before") += v;
                continue;
            }
            last = Some((i, j));
            rowval.push(i);
            nzval.push(v);
            colptr[j + 1] += 1;
        }
        for j in 0..self.n {
            colptr[j + 1] += colptr[j];
        }
        CscMatrix::new(self.m, self.n, colptr, rowval, nzval)
    }
}

impl Mpc {
    pub fn new(params: MpcParams) -> Self {
        Self {
            params,
            wb: 0.33,
            s_max: 0.4189,
            sv_max: 3.2,
            z_prev: Vec::new(),
            u_prev: Vec::new(),
            have_prev: false,
            failures: 0,
            iterations: 0,
            predicted: Vec::new(),
            reference: Vec::new(),
            half_width: 0.1,
            laser_x: 0.27,
            n_constraints: 0,
            max_slack: 0.0,
        }
    }

    /// `(d_left, d_right)` of the plan at each reference state.
    fn ref_bounds(plan: &[Wpnt], refs: &[[f64; NX]]) -> Vec<(f64, f64)> {
        refs.iter()
            .map(|r| {
                let mut best = (f64::INFINITY, (0.0, 0.0));
                for w in plan {
                    let d = (w.x_m - r[0]).powi(2) + (w.y_m - r[1]).powi(2);
                    if d < best.0 {
                        best = (d, (w.d_left, w.d_right));
                    }
                }
                best.1
            })
            .collect()
    }

    /// Half-planes for the linearisation trajectory `zbar`.
    fn constraints(
        &self,
        refs: &[[f64; NX]],
        bounds: &[(f64, f64)],
        zbar: &[[f64; NX]],
        discs: &[Disc],
        scan_pts: &[[f64; 2]],
    ) -> Vec<PosCon> {
        let p = self.params;
        let dt = p.dt;
        let mut out = Vec::new();
        for t in 1..refs.len() {
            let r = refs[t];
            let (sn, cs) = r[3].sin_cos();
            let n = [-sn, cs];
            let nr = n[0] * r[0] + n[1] * r[1];
            let (dl, dr) = bounds[t];
            if p.track_constraints && dl > 0.0 && dr > 0.0 {
                let m = self.half_width + p.track_margin;
                out.push(PosCon {
                    t,
                    a: n,
                    b: nr + (dl - m).max(0.0),
                });
                out.push(PosCon {
                    t,
                    a: [-n[0], -n[1]],
                    b: -nr + (dr - m).max(0.0),
                });
            }
            let pb = [zbar[t][0], zbar[t][1]];
            let mut add = |c: [f64; 2], rad: f64| {
                let (dx, dy) = (pb[0] - c[0], pb[1] - c[1]);
                let dist = dx.hypot(dy);
                if dist > rad + p.obstacle_influence {
                    return;
                }
                let a = if dist > rad && dist > 1e-6 {
                    [dx / dist, dy / dist]
                } else {
                    // Inside the disc: push towards the side of the corridor with more room.
                    let ec = n[0] * (c[0] - r[0]) + n[1] * (c[1] - r[1]);
                    let room_left = dl - (ec + rad);
                    let room_right = dr - (-ec + rad);
                    if room_left >= room_right {
                        n
                    } else {
                        [-n[0], -n[1]]
                    }
                };
                // aᵀ(p - c) ≥ rad  ⇔  -aᵀ p ≤ -aᵀ c - rad
                out.push(PosCon {
                    t,
                    a: [-a[0], -a[1]],
                    b: -(a[0] * c[0] + a[1] * c[1]) - rad,
                });
            };
            for d in discs {
                let tt = t as f64 * dt;
                add([d.c[0] + d.v[0] * tt, d.c[1] + d.v[1] * tt], d.r);
            }
            if !scan_pts.is_empty() {
                let near = scan_pts
                    .iter()
                    .min_by(|a, b| {
                        let da = (a[0] - pb[0]).powi(2) + (a[1] - pb[1]).powi(2);
                        let db = (b[0] - pb[0]).powi(2) + (b[1] - pb[1]).powi(2);
                        da.total_cmp(&db)
                    })
                    .copied();
                if let Some(c) = near {
                    add(c, self.half_width + p.obstacle_margin);
                }
            }
        }
        out
    }

    /// Reference states along `plan` from the car's position, `T+1` of them.
    fn reference(&self, plan: &[Wpnt], yaw0: f64) -> Vec<[f64; NX]> {
        let p = self.params;
        let t_len = p.horizon;
        let mut out = Vec::with_capacity(t_len + 1);
        // Cumulative arc length along the plan.
        let mut cum = vec![0.0; plan.len()];
        for i in 1..plan.len() {
            cum[i] =
                cum[i - 1] + (plan[i].x_m - plan[i - 1].x_m).hypot(plan[i].y_m - plan[i - 1].y_m);
        }
        let mut dist = 0.0;
        let mut prev_yaw = yaw0;
        for _ in 0..=t_len {
            let i = cum.partition_point(|&c| c <= dist).clamp(1, plan.len() - 1) - 1;
            let span = (cum[i + 1] - cum[i]).max(1e-9);
            let f = ((dist - cum[i]) / span).clamp(0.0, 1.0);
            let (a, b) = (&plan[i], &plan[i + 1]);
            let v = (a.vx_mps + f * (b.vx_mps - a.vx_mps)) * p.speed_scale;
            let yaw_raw = a.psi_rad + f * wrap_angle(b.psi_rad - a.psi_rad);
            let yaw = prev_yaw + wrap_angle(yaw_raw - prev_yaw);
            prev_yaw = yaw;
            out.push([
                a.x_m + f * (b.x_m - a.x_m),
                a.y_m + f * (b.y_m - a.y_m),
                v,
                yaw,
            ]);
            dist += v.max(0.5) * p.dt;
        }
        out
    }

    /// Discrete linearisation at `(z̄, ū)`: returns `(A, B, C)`.
    fn linearise(
        &self,
        z: &[f64; NX],
        u: &[f64; NU],
    ) -> ([[f64; NX]; NX], [[f64; NU]; NX], [f64; NX]) {
        let dt = self.params.dt;
        let (v, yaw, d) = (z[2], z[3], u[1]);
        let (s, c) = yaw.sin_cos();
        let cd2 = d.cos().powi(2);
        let mut a = [[0.0; NX]; NX];
        for (i, row) in a.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        a[0][2] = dt * c;
        a[0][3] = -dt * v * s;
        a[1][2] = dt * s;
        a[1][3] = dt * v * c;
        a[3][2] = dt * d.tan() / self.wb;
        let mut b = [[0.0; NU]; NX];
        b[2][0] = dt;
        b[3][1] = dt * v / (self.wb * cd2);
        let cvec = [
            dt * v * s * yaw,
            -dt * v * c * yaw,
            0.0,
            -dt * v * d / (self.wb * cd2),
        ];
        (a, b, cvec)
    }

    /// Builds and solves the QP. Returns the states and inputs, or `None` on failure.
    #[allow(clippy::type_complexity, clippy::too_many_arguments)]
    fn solve(
        &mut self,
        z0: [f64; NX],
        refs: &[[f64; NX]],
        zbar: &[[f64; NX]],
        ubar: &[[f64; NU]],
        v_max: f64,
        u_last: [f64; NU],
        cons: &[PosCon],
    ) -> Option<(Vec<[f64; NX]>, Vec<[f64; NU]>)> {
        let p = self.params;
        let t_len = p.horizon;
        let nz = NX * (t_len + 1);
        let nzu = nz + NU * t_len;
        let n = nzu + cons.len();
        let si = |k: usize| nzu + k;
        let zi = |t: usize, k: usize| t * NX + k;
        let ui = |t: usize, k: usize| nz + t * NU + k;

        // Cost: ½ xᵀPx + qᵀx (P upper triangular).
        let mut pm = Triplets::new(n, n);
        let mut q = vec![0.0; n];
        for t in 1..=t_len {
            let w = if t == t_len { p.qf } else { p.q };
            for k in 0..NX {
                pm.add(zi(t, k), zi(t, k), 2.0 * w[k]);
                q[zi(t, k)] -= 2.0 * w[k] * refs[t][k];
            }
        }
        for t in 0..t_len {
            for k in 0..NU {
                let mut diag = 2.0 * p.r[k];
                // Rd on u_{t+1} - u_t; the first step is against the last applied input.
                diag += 2.0 * p.rd[k];
                if t + 1 < t_len {
                    diag += 2.0 * p.rd[k];
                    pm.add(ui(t, k), ui(t + 1, k), -2.0 * p.rd[k]);
                }
                pm.add(ui(t, k), ui(t, k), diag);
                if t == 0 {
                    q[ui(0, k)] -= 2.0 * p.rd[k] * u_last[k];
                }
            }
        }
        for k in 0..cons.len() {
            pm.add(si(k), si(k), 2.0 * p.slack_rho2);
            q[si(k)] += p.slack_rho1;
        }

        // Equalities: z_0 = z0, z_{t+1} - A z_t - B u_t = C.
        let mut am = Triplets::new(0, n);
        let mut b = Vec::new();
        let mut row = 0;
        for (k, &v) in z0.iter().enumerate() {
            am.add(row, zi(0, k), 1.0);
            b.push(v);
            row += 1;
        }
        for t in 0..t_len {
            let (a, bb, c) = self.linearise(&zbar[t], &ubar[t]);
            for i in 0..NX {
                am.add(row, zi(t + 1, i), 1.0);
                for (j, &v) in a[i].iter().enumerate() {
                    am.add(row, zi(t, j), -v);
                }
                for (j, &v) in bb[i].iter().enumerate() {
                    am.add(row, ui(t, j), -v);
                }
                b.push(c[i]);
                row += 1;
            }
        }
        let n_eq = row;
        // Inequalities as Ax + s = b, s ≥ 0, i.e. Ax ≤ b.
        let mut le = |am: &mut Triplets, b: &mut Vec<f64>, idx: &[(usize, f64)], hi: f64| {
            for &(j, v) in idx {
                am.add(row, j, v);
            }
            b.push(hi);
            row += 1;
        };
        let dsteer = self.sv_max * p.dt;
        for t in 0..t_len {
            le(&mut am, &mut b, &[(ui(t, 0), 1.0)], p.a_max);
            le(&mut am, &mut b, &[(ui(t, 0), -1.0)], p.a_max);
            le(&mut am, &mut b, &[(ui(t, 1), 1.0)], self.s_max);
            le(&mut am, &mut b, &[(ui(t, 1), -1.0)], self.s_max);
            if t == 0 {
                le(&mut am, &mut b, &[(ui(0, 1), 1.0)], u_last[1] + dsteer);
                le(&mut am, &mut b, &[(ui(0, 1), -1.0)], -u_last[1] + dsteer);
            } else {
                le(
                    &mut am,
                    &mut b,
                    &[(ui(t, 1), 1.0), (ui(t - 1, 1), -1.0)],
                    dsteer,
                );
                le(
                    &mut am,
                    &mut b,
                    &[(ui(t, 1), -1.0), (ui(t - 1, 1), 1.0)],
                    dsteer,
                );
            }
        }
        for t in 1..=t_len {
            le(&mut am, &mut b, &[(zi(t, 2), 1.0)], v_max);
            le(&mut am, &mut b, &[(zi(t, 2), -1.0)], 0.0);
        }
        for (k, c) in cons.iter().enumerate() {
            le(
                &mut am,
                &mut b,
                &[(zi(c.t, 0), c.a[0]), (zi(c.t, 1), c.a[1]), (si(k), -1.0)],
                c.b,
            );
            le(&mut am, &mut b, &[(si(k), -1.0)], 0.0);
        }
        am.m = row;
        let n_ineq = row - n_eq;
        let cones: Vec<SupportedConeT<f64>> = vec![ZeroConeT(n_eq), NonnegativeConeT(n_ineq)];
        let settings = DefaultSettingsBuilder::default()
            .verbose(false)
            .max_iter(50)
            .build()
            .ok()?;
        let pc = pm.csc();
        let ac = am.csc();
        let mut solver = DefaultSolver::new(&pc, &q, &ac, &b, &cones, settings).ok()?;
        solver.solve();
        self.iterations = solver.info.iterations;
        if !matches!(
            solver.solution.status,
            SolverStatus::Solved | SolverStatus::AlmostSolved
        ) {
            return None;
        }
        let x = &solver.solution.x;
        let zs = (0..=t_len)
            .map(|t| [x[zi(t, 0)], x[zi(t, 1)], x[zi(t, 2)], x[zi(t, 3)]])
            .collect();
        let us = (0..t_len).map(|t| [x[ui(t, 0)], x[ui(t, 1)]]).collect();
        self.n_constraints = cons.len();
        self.max_slack = (0..cons.len()).map(|k| x[si(k)]).fold(0.0, f64::max);
        Some((zs, us))
    }
}

impl Controller for Mpc {
    fn name(&self) -> &'static str {
        if self.params.constrained() {
            "mpc_obs"
        } else {
            "mpc"
        }
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.half_width = ctx.vehicle.width / 2.0;
        self.laser_x = ctx.laser_x;
        self.wb = ctx.vehicle.lf + ctx.vehicle.lr;
        self.s_max = ctx.vehicle.s_max;
        self.sv_max = ctx.vehicle.sv_max;
        self.have_prev = false;
        self.failures = 0;
        self.z_prev.clear();
        self.u_prev.clear();
    }

    fn control(&mut self, obs: &Obs, plan: &LocalPlan) -> AckermannCmd {
        let p = self.params;
        if plan.wpnts.len() < 2 || p.horizon == 0 {
            return AckermannCmd::default();
        }
        let o = obs.odom;
        let v = o.vx.hypot(o.vy);
        let z0 = [o.x, o.y, v, o.yaw];
        let refs = self.reference(&plan.wpnts, o.yaw);
        let v_max =
            plan.wpnts.iter().fold(0.0f64, |m, w| m.max(w.vx_mps)) * p.speed_scale * p.v_cap;
        let t_len = p.horizon;
        let u_last = if self.have_prev {
            self.u_prev[0]
        } else {
            [0.0, obs.steer]
        };

        // Linearisation trajectory: previous solution shifted, or the reference.
        let (mut zbar, mut ubar): (Vec<[f64; NX]>, Vec<[f64; NU]>) = if self.have_prev {
            let mut zs: Vec<_> = self.z_prev[1..].to_vec();
            zs.push(*self.z_prev.last().expect("non-empty"));
            let mut us: Vec<_> = self.u_prev[1..].to_vec();
            us.push(*self.u_prev.last().expect("non-empty"));
            zs[0] = z0;
            // Keep the yaw continuous with the current heading.
            for z in zs.iter_mut() {
                z[3] = o.yaw + wrap_angle(z[3] - o.yaw);
            }
            (zs, us)
        } else {
            let mut zs = refs.clone();
            zs[0] = z0;
            (zs, vec![[0.0, 0.0]; t_len])
        };

        let bounds = if p.track_constraints {
            Self::ref_bounds(&plan.wpnts, &refs)
        } else {
            vec![(0.0, 0.0); refs.len()]
        };
        let discs: Vec<Disc> = if p.obstacles == ObstacleSource::Detector {
            obs.obstacles
                .iter()
                .map(|ob| {
                    let (tx, ty) = obs.refline.conv.derivative(ob.s_center);
                    let nrm = tx.hypot(ty).max(1e-9);
                    let (tx, ty) = (tx / nrm, ty / nrm);
                    Disc {
                        c: [ob.x_m, ob.y_m],
                        v: [ob.vs * tx - ob.vd * ty, ob.vs * ty + ob.vd * tx],
                        r: ob.size.max(0.1) / 2.0 + self.half_width + p.obstacle_margin,
                    }
                })
                .collect()
        } else {
            Vec::new()
        };
        let scan_pts: Vec<[f64; 2]> = if p.obstacles == ObstacleSource::Scan {
            let sc = obs.scan;
            let (sy, cy) = o.yaw.sin_cos();
            let (lx, ly) = (o.x + self.laser_x * cy, o.y + self.laser_x * sy);
            sc.ranges
                .iter()
                .enumerate()
                .step_by(2)
                .filter(|(_, r)| r.is_finite() && **r > 0.05 && **r < 8.0)
                .map(|(i, &r)| {
                    let a = o.yaw + sc.angle_min + i as f64 * sc.angle_increment;
                    [lx + r * a.cos(), ly + r * a.sin()]
                })
                .collect()
        } else {
            Vec::new()
        };
        let mut sol = None;
        for _ in 0..p.iterations.max(1) {
            let cons = if p.constrained() {
                self.constraints(&refs, &bounds, &zbar, &discs, &scan_pts)
            } else {
                Vec::new()
            };
            match self.solve(z0, &refs, &zbar, &ubar, v_max.max(0.5), u_last, &cons) {
                Some((zs, us)) => {
                    zbar.clone_from(&zs);
                    ubar.clone_from(&us);
                    sol = Some((zs, us));
                }
                None => break,
            }
        }
        self.reference = refs;
        match sol {
            Some((zs, us)) => {
                let lead = p.speed_lead.min(t_len);
                let cmd = AckermannCmd {
                    steering_angle: us[0][1],
                    speed: zs[lead][2].max(0.0),
                    ..Default::default()
                };
                self.predicted = zs.iter().map(|z| [z[0], z[1]]).collect();
                self.z_prev = zs;
                self.u_prev = us;
                self.have_prev = true;
                cmd
            }
            None => {
                self.failures += 1;
                self.have_prev = false;
                // Fall back to the first plan point's speed, straight wheels held.
                AckermannCmd {
                    steering_angle: u_last[1],
                    speed: plan.wpnts[0].vx_mps * p.speed_scale,
                    ..Default::default()
                }
            }
        }
    }

    fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            iterations: self.iterations,
            failures: self.failures,
            predicted: self.predicted.clone(),
            error: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(v: f64) -> Vec<Wpnt> {
        (0..200)
            .map(|i| Wpnt {
                x_m: i as f64 * 0.1,
                s_m: i as f64 * 0.1,
                vx_mps: v,
                ..Default::default()
            })
            .collect()
    }

    #[test]
    fn triplets_build_a_valid_csc_and_sum_duplicates() {
        let mut t = Triplets::new(2, 2);
        t.add(0, 0, 1.0);
        t.add(1, 1, 2.0);
        t.add(0, 0, 0.5);
        t.add(0, 1, 3.0);
        let m = t.csc();
        assert_eq!(m.colptr, vec![0, 1, 3]);
        assert_eq!(m.rowval, vec![0, 0, 1]);
        assert_eq!(m.nzval, vec![1.5, 3.0, 2.0]);
    }

    #[test]
    fn straight_line_from_rest_accelerates_without_steering() {
        let mut m = Mpc::new(MpcParams::default());
        let refs = m.reference(&line(3.0), 0.0);
        let zbar = refs.clone();
        let ubar = vec![[0.0, 0.0]; m.params.horizon];
        let (zs, us) = m
            .solve(
                [0.0, 0.0, 0.0, 0.0],
                &refs,
                &zbar,
                &ubar,
                5.0,
                [0.0, 0.0],
                &[],
            )
            .unwrap();
        assert!(us[0][0] > 0.5, "accelerates: {:?}", us[0]);
        assert!(us.iter().all(|u| u[1].abs() < 1e-3));
        assert!(zs.last().unwrap()[2] > 0.5);
    }

    #[test]
    fn lateral_offset_steers_back_and_respects_rate_limit() {
        let mut m = Mpc::new(MpcParams::default());
        let refs = m.reference(&line(3.0), 0.0);
        let mut zbar = refs.clone();
        zbar[0] = [0.0, 0.5, 3.0, 0.0];
        let ubar = vec![[0.0, 0.0]; m.params.horizon];
        let (_, us) = m
            .solve(
                [0.0, 0.5, 3.0, 0.0],
                &refs,
                &zbar,
                &ubar,
                5.0,
                [0.0, 0.0],
                &[],
            )
            .unwrap();
        // The line is to the right: negative steering, at most sv_max * dt in the first step.
        assert!(us[0][1] < 0.0);
        assert!(us[0][1] >= -m.sv_max * m.params.dt - 1e-6);
        for w in us.windows(2) {
            assert!((w[1][1] - w[0][1]).abs() <= m.sv_max * m.params.dt + 1e-6);
        }
    }

    fn corridor(v: f64, dl: f64, dr: f64) -> Vec<Wpnt> {
        (0..200)
            .map(|i| Wpnt {
                x_m: i as f64 * 0.1,
                s_m: i as f64 * 0.1,
                vx_mps: v,
                d_left: dl,
                d_right: dr,
                ..Default::default()
            })
            .collect()
    }

    #[test]
    fn obstacle_on_the_line_is_passed_on_the_roomier_side() {
        let mut m = Mpc::new(MpcParams {
            iterations: 3,
            horizon: 12,
            ..MpcParams::obstacle_aware()
        });
        let plan = corridor(3.0, 0.4, 1.2); // more room on the right
        let refs = m.reference(&plan, 0.0);
        let bounds = Mpc::ref_bounds(&plan, &refs);
        let disc = Disc {
            c: [2.5, 0.0],
            v: [0.0, 0.0],
            r: 0.4,
        };
        let mut zbar = refs.clone();
        zbar[0] = [0.0, 0.0, 3.0, 0.0];
        let mut ubar = vec![[0.0, 0.0]; m.params.horizon];
        let mut zs = Vec::new();
        for _ in 0..3 {
            let cons = m.constraints(&refs, &bounds, &zbar, &[disc], &[]);
            assert!(!cons.is_empty());
            let (z, u) = m
                .solve(
                    [0.0, 0.0, 3.0, 0.0],
                    &refs,
                    &zbar,
                    &ubar,
                    5.0,
                    [0.0, 0.0],
                    &cons,
                )
                .unwrap();
            zbar.clone_from(&z);
            ubar = u;
            zs = z;
        }
        // Every predicted position near the obstacle keeps (almost) the clearance, on the right.
        for z in &zs {
            if (z[0] - 2.5).abs() < 0.3 {
                assert!(z[1] < -0.3, "passes right: {z:?}");
                assert!((z[0] - 2.5).hypot(z[1]) > 0.38, "clearance {z:?}");
            }
        }
        assert!(m.max_slack < 0.05, "slack {}", m.max_slack);
    }

    #[test]
    fn track_constraints_keep_the_plan_inside_the_corridor() {
        let mut m = Mpc::new(MpcParams {
            track_constraints: true,
            ..MpcParams::default()
        });
        let plan = corridor(3.0, 0.3, 0.3);
        let refs = m.reference(&plan, 0.0);
        let bounds = Mpc::ref_bounds(&plan, &refs);
        // Start 0.5 m left of the line, outside the 0.3 - 0.1 - 0.1 = 0.1 m allowed offset.
        let mut zbar = refs.clone();
        zbar[0] = [0.0, 0.5, 3.0, 0.0];
        let cons = m.constraints(&refs, &bounds, &zbar, &[], &[]);
        assert_eq!(cons.len(), 2 * m.params.horizon);
        let ubar = vec![[0.0, 0.0]; m.params.horizon];
        let (zs, _) = m
            .solve(
                [0.0, 0.5, 3.0, 0.0],
                &refs,
                &zbar,
                &ubar,
                5.0,
                [0.0, 0.0],
                &cons,
            )
            .unwrap();
        // The unconstrained plan returns slowly; this one is pulled in, using slack only early.
        let last = zs.last().unwrap();
        assert!(last[1] < 0.15, "{last:?}");
    }
}
