//! `defend`: a scripted defending opponent for the racecraft scenarios (bench only).
//!
//! It drives the bench's reference line with pure pursuit (look-ahead `1.0 + 0.3·v` m,
//! the default zoo opponent's) at `plan_speed_scale` × the reference speed. When another
//! car (from ground truth: this is a bench prop, not a driver) is between one car length
//! and `trigger_m` behind it along the track (not yet alongside: moving over on a car
//! that is alongside would be an illegal block), it moves `cover_m` towards the inside of the next corner
//! (the largest |κ| in the next 15 m). The offset is clipped to the track width minus
//! 0.25 m and slewed at 1 m/s laterally. When the threat is gone it returns to the line.
//! While another car is alongside (|Δs| < one car length) it does not move its offset
//! towards that car (no squeezing). It never brakes for anything; it only defends the
//! inside. (Version 2: the first version also slewed back to the line into a car
//! alongside, which no planner can avoid except by never passing.)
//!
//! Parameters (scenario parameters, not driver knobs): `plan_speed_scale` (k),
//! `trigger_m` (3.0), `cover_m` (0.4).

use serde::{Deserialize, Serialize};
use unicorn_core::math::wrap_angle;
use unicorn_core::msgs::AckermannCmd;
use unicorn_zoo::{Behaviour, LocalPlan, Obs, Policy, SlotCtx};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct DefendParams {
    pub plan_speed_scale: f64,
    pub trigger_m: f64,
    pub cover_m: f64,
    /// 1: the first version (also slews back into a car alongside); 2: never moves
    /// towards a car alongside.
    pub version: u8,
}

impl Default for DefendParams {
    fn default() -> Self {
        Self {
            plan_speed_scale: 0.9,
            trigger_m: 3.0,
            cover_m: 0.4,
            version: 2,
        }
    }
}

pub struct Defender {
    p: DefendParams,
    wheelbase: f64,
    s_max: f64,
    dt: f64,
    car_len: f64,
    d_cmd: f64,
    plan: LocalPlan,
}

impl Defender {
    pub fn new(p: DefendParams) -> Self {
        Self {
            p,
            wheelbase: 0.33,
            s_max: 0.42,
            dt: 0.02,
            car_len: 0.58,
            d_cmd: 0.0,
            plan: LocalPlan::default(),
        }
    }
}

impl Policy for Defender {
    fn name(&self) -> &'static str {
        "defend"
    }

    fn reset(&mut self, ctx: &SlotCtx) {
        self.wheelbase = ctx.vehicle.lf + ctx.vehicle.lr;
        self.s_max = ctx.vehicle.s_max;
        self.dt = ctx.dt;
        self.car_len = ctx.vehicle.length;
        self.d_cmd = 0.0;
    }

    fn act(&mut self, obs: &Obs) -> AckermannCmd {
        let rl = obs.refline;
        let len = rl.length;
        let o = obs.odom;
        let (s, _d) = obs
            .frenet
            .map(|f| (f.s, f.d))
            .unwrap_or_else(|| rl.conv.get_frenet(o.x, o.y));
        let at = |s: f64| {
            let s = s.rem_euclid(len);
            let i = rl
                .wpnts
                .partition_point(|w| w.s_m <= s)
                .clamp(1, rl.wpnts.len() - 1)
                - 1;
            &rl.wpnts[i]
        };
        // A car close behind?
        let threat = obs.truth.iter().filter(|t| !t.is_static).any(|t| {
            let (ts, _) = rl.conv.get_frenet(t.x, t.y);
            let mut ds = (ts - s).rem_euclid(len);
            if ds > len / 2.0 {
                ds -= len;
            }
            ds < -self.car_len && ds > -self.p.trigger_m
        });
        let mut target = 0.0;
        if threat {
            let mut best = (0.0f64, 0.0f64);
            let mut x = 0.0;
            while x <= 15.0 {
                let w = at(s + x);
                if w.kappa_radpm.abs() > best.0.abs() {
                    best = (w.kappa_radpm, x);
                }
                x += 0.25;
            }
            let w = at(s + best.1);
            let room = if best.0 >= 0.0 { w.d_left } else { w.d_right } - 0.25;
            target = best.0.signum() * self.p.cover_m.min(room.max(0.0));
        }
        // Never move towards a car that is alongside (|Δs| < one car length): covering
        // a line is allowed, squeezing a car that is level is not.
        let mut toward_blocked = 0.0f64; // +1: a car alongside on the left, -1: on the right
        for t in obs.truth.iter().filter(|t| !t.is_static) {
            let (ts, td) = rl.conv.get_frenet(t.x, t.y);
            let mut ds = (ts - s).rem_euclid(len);
            if ds > len / 2.0 {
                ds -= len;
            }
            if ds.abs() < self.car_len {
                toward_blocked = (td - self.d_cmd).signum();
            }
        }
        let step = 1.0 * self.dt;
        let mut delta = (target - self.d_cmd).clamp(-step, step);
        if self.p.version >= 2 && toward_blocked != 0.0 && delta.signum() == toward_blocked {
            delta = 0.0;
        }
        self.d_cmd += delta;
        let v = o.vx.hypot(o.vy);
        let la = 1.0 + 0.3 * v;
        let (tx, ty) = rl.conv.get_cartesian((s + la).rem_euclid(len), self.d_cmd);
        let dist = (tx - o.x).hypot(ty - o.y).max(1e-3);
        let eta = wrap_angle((ty - o.y).atan2(tx - o.x) - o.yaw);
        let steer = (2.0 * self.wheelbase * eta.sin() / dist)
            .atan()
            .clamp(-self.s_max, self.s_max);
        let speed = self.p.plan_speed_scale * at(s + 0.3 * v).vx_mps;
        self.plan.behaviour = Some(Behaviour {
            state: if threat {
                "DEFEND".into()
            } else {
                "RACE".into()
            },
            ..Default::default()
        });
        AckermannCmd {
            stamp: obs.stamp,
            steering_angle: steer,
            speed,
            ..Default::default()
        }
    }

    fn plan(&self) -> Option<&LocalPlan> {
        Some(&self.plan)
    }
}
