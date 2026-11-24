//! Prototype 2: a sampling-based optimiser (MPPI) with the lattice's objective and
//! constraints. Used to compare against the lattice (docs/next/DESIGN.md §5); `next`
//! uses the lattice.
//!
//! Model predictive path integral control, from G. Williams, A. Aldrich,
//! E. A. Theodorou, "Model predictive path integral control: from theory to parallel
//! computation" (J. Guidance, Control, and Dynamics 40(2), 2017), written from the paper:
//! - `K` perturbed control sequences of `(steering target, acceleration)` are rolled out
//!   through a kinematic bicycle with the steering slew limit.
//! - The weights are `exp(−(J − J_min)/λ)` and the mean is updated with the weighted
//!   noise.
//!
//! **Cost** `J`: minus the progress along the raceline at the horizon, plus `L_track`
//! (more than any progress) per violated step. A step is violated if any of these holds:
//! - the footprint leaves the corridor;
//! - it overlaps a predicted object plus the margin;
//! - it breaks the responsibility-sensitive gap;
//! - it exceeds the friction circle.
//!
//! Algorithmic constants (not tuned; fixed at sensible orders of magnitude):
//! - `K = 256` samples and `N = 20` steps over the derived horizon;
//! - noise σ_δ is one step of steering slew (`sv_max·dt_p`), σ_a = a_brake / 2;
//! - λ is set each tick so that λ equals the mean feasible cost spread (`mean(J − J_min)`),
//!   which makes the weights scale-free.

use crate::lattice::{Plan, Sample};
use crate::line::Line;
use crate::physics::{Derived, Physical};
use crate::predict::Agent;
use crate::world::World;
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};

const K: usize = 256;
const N: usize = 20;

pub struct Sampler {
    /// Mean sequence `(steer target, accel)`.
    mean: Vec<[f64; 2]>,
    rng: ChaCha8Rng,
    last_t: Option<f64>,
}

impl Default for Sampler {
    fn default() -> Self {
        Self {
            mean: vec![[0.0, 0.0]; N],
            rng: ChaCha8Rng::seed_from_u64(0),
            last_t: None,
        }
    }
}

struct Roll {
    cost: f64,
    states: Vec<[f64; 5]>, // x, y, psi, v, delta
    sd: Vec<(f64, f64)>,
}

impl Sampler {
    pub fn reset(&mut self, seed: u64) {
        self.mean = vec![[0.0, 0.0]; N];
        self.rng = ChaCha8Rng::seed_from_u64(seed ^ 0x5a5a);
        self.last_t = None;
    }

    #[allow(clippy::too_many_arguments)]
    fn rollout(
        u: &[[f64; 2]],
        x0: [f64; 5],
        s0: f64,
        line: &Line,
        p: &Physical,
        dv: &Derived,
        margin: f64,
        agents: &[Agent],
        world: &World,
        keep: bool,
    ) -> Roll {
        let dt = dv.horizon / N as f64;
        let mut st = x0;
        let mut cost = 0.0;
        let mut states = Vec::new();
        let mut sd = Vec::new();
        let mut hint = None;
        let mut s_prev = s0;
        let mut prog = 0.0;
        let big = line.length;
        for (k, uk) in u.iter().enumerate() {
            // Steering slew towards the target, then acceleration with the motor limit.
            let ds_max = p.veh.sv_max * dt;
            st[4] += (uk[0] - st[4]).clamp(-ds_max, ds_max);
            st[4] = st[4].clamp(p.veh.s_min, p.veh.s_max);
            let a = uk[1].clamp(
                -p.brake_limit(st[3], dv.a_brake, dv.stab_frac),
                p.a_drive(st[3]),
            );
            let v1 = (st[3] + a * dt).max(0.0);
            let vm = 0.5 * (st[3] + v1);
            st[2] += vm * st[4].tan() / p.wheelbase * dt;
            st[0] += vm * st[2].cos() * dt;
            st[1] += vm * st[2].sin() * dt;
            st[3] = v1;
            let (s, d, i) = line.project(st[0], st[1], hint, 12);
            hint = Some(i);
            prog += line.ds_between(s_prev, s);
            s_prev = s;
            let t = (k + 1) as f64 * dt;
            let mut viol = false;
            // Friction circle (kinematic lateral acceleration plus longitudinal).
            let lat = st[3] * st[3] * st[4].tan().abs() / p.wheelbase;
            if lat.hypot(a.abs()) > dv.a_tot * 1.05 {
                viol = true;
            }
            let (lo, hi) = line.bounds_at(s);
            let th = wrap(st[2] - line.psi_at(s));
            let ext = dv.front * th.sin().abs();
            if d < lo + ext || d > hi - ext {
                viol = true;
            }
            for ag in agents {
                let sa = ag.s_at(t);
                let gap_s = line.ds_between(s, sa);
                let lat_need = dv.half_w + ag.half_w + margin;
                let long_need = if gap_s >= 0.0 { dv.front } else { dv.rear } + ag.half_l;
                if (d - ag.d_at(t)).abs() < lat_need {
                    if gap_s.abs() < long_need {
                        viol = true;
                    } else if gap_s > 0.0 {
                        let gap = gap_s - long_need - margin;
                        if st[3] * st[3] > ag.vs * ag.vs + 2.0 * dv.a_brake * gap.max(0.0) {
                            viol = true;
                        }
                    }
                }
            }
            for &(ps, pd) in world.statics_near(s - dv.rear - margin, s + dv.front + margin, line) {
                let r = line.ds_between(s, ps);
                if r > -dv.rear - margin
                    && r < dv.front + margin
                    && (pd - d).abs() < dv.half_w + margin
                {
                    viol = true;
                }
            }
            if viol {
                cost += big;
            }
            if keep {
                states.push(st);
                sd.push((s, d));
            }
        }
        cost -= prog;
        Roll { cost, states, sd }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn plan(
        &mut self,
        line: &Line,
        p: &Physical,
        dv: &Derived,
        margin: f64,
        s0: f64,
        d0: f64,
        e_psi: f64,
        v0: f64,
        world: &World,
    ) -> Plan {
        let agents = &world.agents[..];
        let dt = dv.horizon / N as f64;
        let [x, y] = line.xy(s0, d0);
        let psi = wrap(line.psi_at(s0) + e_psi);
        let delta0 = self.mean[0][0];
        let x0 = [x, y, psi, v0, delta0];
        // Warm start: shift by the elapsed control periods (one step per dt_p).
        // Here: shift by one control period worth, interpolated.
        let frac = (p.dt / dt).min(1.0);
        let mut shifted = self.mean.clone();
        for (k, sh) in shifted.iter_mut().enumerate() {
            let a = self.mean[k];
            let b = self.mean[(k + 1).min(N - 1)];
            *sh = [a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac];
        }
        // Seed the mean with the raceline (pure pursuit on the line) if it was empty.
        if self.last_t.is_none() {
            for (k, m) in shifted.iter_mut().enumerate() {
                let s = s0 + v0.max(1.0) * dt * k as f64;
                m[0] = (p.wheelbase * line.kappa_at(s)).atan();
                m[1] = 0.0;
            }
        }
        self.last_t = Some(0.0);
        let n_d = Normal::new(0.0, p.veh.sv_max * dt).expect("finite");
        let n_a = Normal::new(0.0, dv.a_brake / 2.0).expect("finite");
        let mut noise: Vec<Vec<[f64; 2]>> = Vec::with_capacity(K);
        let mut costs = Vec::with_capacity(K);
        for k in 0..K {
            let eps: Vec<[f64; 2]> = if k == 0 {
                vec![[0.0, 0.0]; N]
            } else {
                (0..N)
                    .map(|_| [n_d.sample(&mut self.rng), n_a.sample(&mut self.rng)])
                    .collect()
            };
            let u: Vec<[f64; 2]> = shifted
                .iter()
                .zip(&eps)
                .map(|(m, e)| [m[0] + e[0], m[1] + e[1]])
                .collect();
            let r = Self::rollout(&u, x0, s0, line, p, dv, margin, agents, world, false);
            costs.push(r.cost);
            noise.push(eps);
        }
        let jmin = costs.iter().cloned().fold(f64::INFINITY, f64::min);
        let feas: Vec<f64> = costs
            .iter()
            .filter(|c| **c < jmin + line.length * 0.5)
            .map(|c| c - jmin)
            .collect();
        let lambda = (feas.iter().sum::<f64>() / feas.len().max(1) as f64).max(1e-3);
        let w: Vec<f64> = costs.iter().map(|c| (-(c - jmin) / lambda).exp()).collect();
        let wsum: f64 = w.iter().sum();
        let mut mean = shifted.clone();
        for k in 0..N {
            let (mut a, mut b) = (0.0, 0.0);
            for j in 0..K {
                a += w[j] * noise[j][k][0];
                b += w[j] * noise[j][k][1];
            }
            mean[k][0] = (mean[k][0] + a / wsum).clamp(p.veh.s_min, p.veh.s_max);
            mean[k][1] = (mean[k][1] + b / wsum).clamp(-dv.a_brake, p.veh.a_max);
        }
        let r = Self::rollout(&mean, x0, s0, line, p, dv, margin, agents, world, true);
        self.mean = mean;
        let mut plan = Plan {
            feasible: r.cost < 0.5 * line.length,
            progress: -r.cost,
            label: "MPPI".into(),
            ..Default::default()
        };
        plan.roll.push(Sample {
            t: 0.0,
            k: 0.0,
            s: s0,
            d: d0,
            v: v0,
            x,
            y,
        });
        for (k, (st, (s, d))) in r.states.iter().zip(&r.sd).enumerate() {
            let q = Sample {
                t: (k + 1) as f64 * dt,
                k: 0.0,
                s: *s,
                d: *d,
                v: st[3],
                x: st[0],
                y: st[1],
            };
            plan.roll.push(q);
        }
        plan.path = plan.roll.clone();
        let k = crate::track::curvatures(&plan.path);
        for (q, kk) in plan.path.iter_mut().zip(k) {
            q.k = kk;
        }
        plan
    }
}

fn wrap(a: f64) -> f64 {
    unicorn_core::math::wrap_angle(a)
}
