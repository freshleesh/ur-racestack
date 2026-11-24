//! Physical parameters, the tuning knobs, and everything derived from them.
//!
//! The split (docs/next/DESIGN.md §3):
//! - [`Physical`]: measured quantities of the car and its actuators. They come from the
//!   vehicle description handed to every driver (`SlotCtx::vehicle`) and the control
//!   period, and they are not tuned.
//! - [`Knobs`]: the only tuning knobs. There are two.
//! - [`Derived`]: every other number the driver uses, computed from the two above. Each
//!   field says how it is derived.

use serde::{Deserialize, Serialize};
use unicorn_sim::VehicleParams;

/// Standard gravity [m/s²].
pub const G: f64 = 9.81;

/// Measured vehicle and actuator quantities.
#[derive(Debug, Clone, Copy)]
pub struct Physical {
    pub veh: VehicleParams,
    /// Wheelbase `lf + lr` [m].
    pub wheelbase: f64,
    /// Control period [s].
    pub dt: f64,
    /// Steering actuation delay [s]. The platform (sim: a two-step buffer at 10 ms)
    /// applies a steering command one control period late.
    pub steer_delay: f64,
    /// Gain of the platform's speed loop [1/s]: commanded acceleration is
    /// `kp · (v_cmd − v)`. The sim (f110_gym) uses `10 · a_max / v_max` when accelerating
    /// and `10 · a_max / |v_min|` when braking.
    pub kp_acc: f64,
    pub kp_brake: f64,
    /// Forward offset of the scanner from the reference point [m].
    pub laser_x: f64,
    /// Localization standard deviation [m] (measured: the pose scatter of the localizer
    /// against a surveyed pose, or the wall-residual spread of scans against the map).
    /// Scan returns within 2σ of a mapped wall are the wall.
    pub loc_sigma: f64,
    /// Operational speed cap [m/s] for staged bring-up (`INFINITY`: off). Not a vehicle
    /// limit: the speed-loop model ([`unicorn_sim::dynamics::pid`]) keeps the true `v_max`.
    pub v_cap: f64,
}

/// Default localization σ [m]: a typical particle-filter scatter on an F1TENTH car.
pub const LOC_SIGMA: f64 = 0.05;

impl Physical {
    pub fn new(veh: &VehicleParams, dt: f64, laser_x: f64) -> Self {
        Self {
            veh: *veh,
            wheelbase: veh.lf + veh.lr,
            dt,
            steer_delay: dt,
            kp_acc: 10.0 * veh.a_max / veh.v_max,
            kp_brake: 10.0 * veh.a_max / (-veh.v_min).max(1e-3),
            laser_x,
            loc_sigma: LOC_SIGMA,
            v_cap: f64::INFINITY,
        }
    }

    /// The platform's speed and steering loops, `(acceleration, steering rate)` for a
    /// command: a proportional speed loop with the measured gains (`kp_acc`, `kp_brake`;
    /// one fifth of them below standstill, as f110_gym) and a bang-bang servo at `sv_max`.
    /// With the default gains it is identical to `unicorn_sim::dynamics::pid`.
    pub fn platform(&self, speed: f64, steer: f64, cur_speed: f64, cur_steer: f64) -> (f64, f64) {
        let steer_diff = steer - cur_steer;
        let sv = if steer_diff.abs() > 1e-4 {
            steer_diff.signum() * self.veh.sv_max
        } else {
            0.0
        };
        let vel_diff = speed - cur_speed;
        let kp = if vel_diff > 0.0 {
            self.kp_acc
        } else {
            self.kp_brake
        };
        let kp = if cur_speed > 0.0 { kp } else { 0.2 * kp };
        (kp * vel_diff, sv)
    }

    /// Understeer gradient [rad/(m/s²)] of the single-track model with linear tyres:
    /// steady-state steering is `δ = L·κ + K·a_y` with
    /// `K = (1/C_Sf − 1/C_Sr) / (μ·g)` (front and rear slip angles `a_y / (μ C_S g)`).
    pub fn understeer(&self) -> f64 {
        (1.0 / self.veh.c_sf - 1.0 / self.veh.c_sr) / (self.veh.mu * G)
    }

    /// Understeer gradient at longitudinal acceleration `a` (load transfer `a·h`):
    /// `K(a) = [lr / (C_Sf (g lr − a h)) − lf / (C_Sr (g lf + a h))] / μ`.
    /// Braking unloads the rear axle and makes `K` negative (oversteer).
    pub fn understeer_at(&self, a: f64) -> f64 {
        let v = &self.veh;
        let front = (G * v.lr - a * v.h).max(1e-3);
        let rear = (G * v.lf + a * v.h).max(1e-3);
        (v.lr / (v.c_sf * front) - v.lf / (v.c_sr * rear)) / v.mu
    }

    /// Largest deceleration (≤ `cap`) at speed `v` that keeps the yaw motion stable with
    /// a factor `frac` on the critical speed: with `K(a) < 0` the single-track model is
    /// unstable above `v_crit² = −L / K(a)`, so require `v² ≤ frac · v_crit²`, i.e.
    /// `K(−a) ≥ −frac · L / v²`.
    pub fn brake_limit(&self, v: f64, cap: f64, frac: f64) -> f64 {
        let k_min = -frac * self.wheelbase / (v * v).max(1e-6);
        if self.understeer_at(-cap) >= k_min {
            return cap;
        }
        let (mut lo, mut hi) = (0.0, cap);
        if self.understeer_at(0.0) < k_min {
            return 0.0;
        }
        for _ in 0..30 {
            let m = 0.5 * (lo + hi);
            if self.understeer_at(-m) >= k_min {
                lo = m;
            } else {
                hi = m;
            }
        }
        lo
    }

    /// Steering for path curvature `kappa` at speed `v` (kinematic + understeer).
    /// The curvature is first limited to the friction limit `μ g / v²`: no tracker may
    /// demand more lateral acceleration than the tyres can give (the crash chain of
    /// docs/IMPROVEMENTS_ko.md demanded 36 m/s² against about 10).
    pub fn steer_for(&self, kappa: f64, v: f64) -> f64 {
        let k_max = self.veh.mu * G / (v * v).max(1e-6);
        let kappa = kappa.clamp(-k_max, k_max);
        ((self.wheelbase * kappa).atan() + self.understeer() * v * v * kappa)
            .clamp(self.veh.s_min, self.veh.s_max)
    }

    /// Pure pursuit (Coulter 1992) to the point `target` from pose `(x, y, yaw)`.
    pub fn pursuit(&self, x: f64, y: f64, yaw: f64, v: f64, target: [f64; 2]) -> f64 {
        let dist = (target[0] - x).hypot(target[1] - y).max(1e-3);
        let eta = unicorn_core::math::wrap_angle((target[1] - y).atan2(target[0] - x) - yaw);
        self.steer_for(2.0 * eta.sin() / dist, v)
    }

    /// Lateral-velocity lag of the tyres [s]: `m v / (C_αf + C_αr)` with the axle
    /// cornering stiffnesses `C_α = μ C_S F_z`, i.e. `v L / (μ g (C_Sf lr + C_Sr lf))`.
    pub fn tyre_lag(&self, v: f64) -> f64 {
        let w = &self.veh;
        v * self.wheelbase / (w.mu * G * (w.c_sf * w.lr + w.c_sr * w.lf))
    }

    /// Look-ahead time of the tracker [s]: the time until a steering command has turned
    /// into lateral motion. That is the steering delay, plus the slew to full lock, plus
    /// the tyre lag.
    pub fn lookahead_time(&self, v: f64) -> f64 {
        self.steer_delay + self.veh.s_max / self.veh.sv_max + self.tyre_lag(v)
    }

    /// Drive force limit of the motor [m/s²] at speed `v` (constant power above
    /// `v_switch`, as in the vehicle model).
    pub fn a_drive(&self, v: f64) -> f64 {
        if v > self.veh.v_switch {
            self.veh.a_max * self.veh.v_switch / v
        } else {
            self.veh.a_max
        }
    }
}

/// The two tuning knobs. One config for every track.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct Knobs {
    /// Fraction of the friction limit `μ g` the plan may use (combined acceleration).
    pub aggressiveness: f64,
    /// Clearance kept from walls and other objects, beyond the car's own footprint [m].
    pub margin: f64,
}

impl Default for Knobs {
    fn default() -> Self {
        // Chosen on the tuning seeds and tracks only (docs/next/RESULTS.md §1).
        Self {
            aggressiveness: 0.6,
            margin: 0.2,
        }
    }
}

/// Everything else, derived from [`Physical`] and [`Knobs`].
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Derived {
    /// Combined acceleration budget `aggressiveness · μ · g` [m/s²] (friction circle).
    pub a_tot: f64,
    /// Braking the plan assumes: `min(a_tot, a_max)`, further limited at speed by yaw
    /// stability ([`Physical::brake_limit`] with `stab_frac`).
    pub a_brake: f64,
    /// Fraction of the critical speed² allowed under braking: the aggressiveness knob.
    pub stab_frac: f64,
    /// Half width and half length of the car [m].
    pub half_w: f64,
    pub half_l: f64,
    /// Extent of the collision body ahead of and behind the reference point [m]. The
    /// platform's environment-collision body (f110_gym) is a box of half length
    /// `wheelbase / 2` around the scanner, so it reaches `laser_x + wheelbase / 2` ahead;
    /// the car body reaches `length / 2`. The larger of the two is used.
    pub front: f64,
    pub rear: f64,
    /// Lateral clearance the raceline keeps from walls: `half_w + margin` [m].
    pub wall_clear: f64,
    /// Planning horizon [s]: time to brake from the track's top speed to rest at
    /// `a_brake`, plus one steering delay. Set per track by [`Derived::with_top_speed`].
    pub horizon: f64,
    /// Pure-pursuit look-ahead time [s]: time for the steering to slew from straight to
    /// full lock (`s_max / sv_max`) plus the steering delay.
    pub lookahead_t: f64,
    /// Minimum look-ahead distance [m]: two wheelbases.
    pub lookahead_min: f64,
    /// Sampling step of every line [m]: half a wheelbase.
    pub ds: f64,
}

impl Derived {
    pub fn new(p: &Physical, k: &Knobs) -> Self {
        let a_tot = k.aggressiveness * p.veh.mu * G;
        Self {
            a_tot,
            a_brake: a_tot.min(p.veh.a_max),
            stab_frac: k.aggressiveness,
            half_w: p.veh.width / 2.0,
            half_l: p.veh.length / 2.0,
            front: (p.veh.length / 2.0).max(p.laser_x + p.wheelbase / 2.0),
            rear: p.veh.length / 2.0,
            wall_clear: p.veh.width / 2.0 + k.margin,
            horizon: 2.0,
            lookahead_t: p.veh.s_max / p.veh.sv_max + p.steer_delay,
            lookahead_min: 2.0 * p.wheelbase,
            ds: p.wheelbase / 2.0,
        }
    }

    /// Seven discs covering the collision body `[-rear, front]` × `±half_w`: offsets along
    /// the heading and the common radius.
    pub fn discs(&self) -> ([f64; 7], f64) {
        let w = 2.0 * self.half_w;
        let span = (self.front + self.rear - w).max(0.0);
        let spacing = span / 6.0;
        let mut off = [0.0; 7];
        for (k, o) in off.iter_mut().enumerate() {
            *o = -self.rear + self.half_w + k as f64 * spacing;
        }
        (off, (spacing / 2.0).hypot(self.half_w))
    }

    pub fn with_top_speed(mut self, p: &Physical, v_top: f64) -> Self {
        self.horizon = v_top / self.a_brake + p.steer_delay;
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn derivations() {
        let v = VehicleParams::default();
        let p = Physical::new(&v, 0.02, 0.27);
        let d = Derived::new(&p, &Knobs::default()).with_top_speed(&p, 8.0);
        assert!((d.a_tot - 0.6 * 1.0489 * G).abs() < 1e-12);
        assert!(d.a_brake <= v.a_max);
        assert!((d.horizon - (8.0 / d.a_brake + 0.02)).abs() < 1e-12);
        assert!((p.kp_acc - 10.0 * 9.51 / 20.0).abs() < 1e-12);
        assert!(d.ds > 0.1 && d.ds < 0.2);
        // Braking makes the car oversteer; the stable braking limit falls with speed.
        assert!(p.understeer_at(0.0) > 0.0 && p.understeer_at(-5.0) < 0.0);
        let (a4, a10) = (p.brake_limit(4.0, 9.5, 1.0), p.brake_limit(10.0, 9.5, 1.0));
        assert!(a4 > a10 && a10 > 0.5, "{a4} {a10}");
        let k = p.understeer_at(-a10);
        assert!((k + p.wheelbase / 100.0).abs() < 1e-6, "{k}");
    }
}
