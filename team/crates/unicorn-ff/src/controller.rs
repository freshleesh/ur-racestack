//! FFController (ff_core.py): one control step from the pose.

use crate::raceline::{Field, Raceline};
use crate::wrap;

#[derive(Debug, Clone)]
pub struct Params {
    pub l: f64,
    pub tau: f64,
    pub zeta: f64,
    pub l_min: f64,
    pub steer_max_left: f64,
    pub steer_max_right: f64,
    pub steer_rate: f64,
    pub speed_scale: f64,
    pub v_max: f64,
    pub v_min_cmd: f64,
    pub accel: f64,
    pub decel: f64,
    pub speed_preview: f64,
    pub v_gain_floor: f64,
    /// feed-forward preview [s]; None = tau
    pub ff_preview: Option<f64>,
    /// body slip: course - heading = slip_offset - slip_k · a_y; slip_k = slip_per_ay (left), slip_right (right,
    /// None = as left)
    pub slip_per_ay: f64,
    pub slip_right: Option<f64>,
    pub slip_offset: f64,
    /// feed-forward of the slip angle's change along the path (0 = off, 1 = full)
    pub slip_ff: f64,
    /// steering gain multiplier for right turns
    pub g_right: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            l: 0.33,
            tau: 0.08,
            zeta: 0.9,
            l_min: 1.0,
            steer_max_left: 0.31,
            steer_max_right: 0.31,
            steer_rate: 8.0,
            speed_scale: 0.3,
            v_max: 3.0,
            v_min_cmd: 0.5,
            accel: 2.0,
            decel: 3.0,
            speed_preview: 0.25,
            v_gain_floor: 0.5,
            ff_preview: None,
            slip_per_ay: 0.0,
            slip_right: None,
            slip_offset: 0.0,
            slip_ff: 0.0,
            g_right: 1.0,
        }
    }
}

/// One step's result (the fields /ff/debug and the node use).
#[derive(Debug, Clone, Copy, Default)]
pub struct Out {
    pub delta: f64,
    pub delta_raw: f64,
    pub v_cmd: f64,
    pub v_tgt: f64,
    pub e: f64,
    pub e_psi: f64,
    pub kappa_ff: f64,
    pub kappa_cmd: f64,
    pub s: f64,
    pub i: usize,
    pub k_e: f64,
    pub k_psi: f64,
    pub saturated: bool,
    pub g_eff: f64,
}

#[derive(Debug, Clone)]
pub struct FFController {
    pub p: Params,
    pub line: Raceline,
    /// steering gain (with a table: the multiplier on it)
    pub g: f64,
    g_tv: Option<Vec<f64>>,
    g_tg: Option<Vec<f64>>,
    /// ILC table (bin spacing, values over one lap); None = off
    pub ilc: Option<(f64, Vec<f64>)>,
    /// Optional global arc-length override for ILC lookup (used when `line` is a local A* path).
    pub ilc_s_override: Option<f64>,
    /// Multiplier in [0, 1] on the ILC curvature correction (fades out during obstacle avoidance).
    pub ilc_weight: f64,
    /// Learned speed factor per raceline bin (`[ds, f...]` of /ilc/speed): the target speed is multiplied by it at
    /// the speed preview point (raceline s, `ilc_s_override` on a local plan), faded to 1 with `ilc_weight`.
    pub speed_ilc: Option<(f64, Vec<f64>)>,
    pub hint: Option<usize>,
    pub delta: f64,
    pub v_cmd: f64,
}

impl FFController {
    pub fn new(line: Raceline, p: Params, g: f64) -> Self {
        Self { p, line, g, g_tv: None, g_tg: None, ilc: None, ilc_s_override: None, ilc_weight: 1.0, speed_ilc: None, hint: None, delta: 0.0, v_cmd: 0.0 }
    }

    /// Speed -> steering gain table; fewer than 2 points or unequal lengths = off.
    pub fn set_g_table(&mut self, tv: &[f64], tg: &[f64]) {
        let ok = tv.len() >= 2 && tv.len() == tg.len();
        self.g_tv = ok.then(|| tv.to_vec());
        self.g_tg = ok.then(|| tg.to_vec());
    }

    pub fn has_g_table(&self) -> bool {
        self.g_tv.is_some()
    }

    /// Linear inside, flat below the first speed, the last slope above the last (floor 0.4).
    pub fn g_table(&self, v: f64) -> f64 {
        let (Some(tv), Some(tg)) = (&self.g_tv, &self.g_tg) else { return 1.0 };
        let n = tv.len();
        if v <= tv[n - 1] {
            if v <= tv[0] {
                return tg[0];
            }
            let i = tv.partition_point(|&x| x <= v).min(n - 1);
            let (a, b) = (i - 1, i);
            return tg[a] + (tg[b] - tg[a]) * (v - tv[a]) / (tv[b] - tv[a]);
        }
        let slope = (tg[n - 1] - tg[n - 2]) / (tv[n - 1] - tv[n - 2]);
        (tg[n - 1] + slope * (v - tv[n - 1])).max(0.4)
    }

    /// The learned speed factor at raceline position s (1 without a table).
    pub fn speed_factor_at(&self, s: f64) -> f64 {
        let Some((ds, f)) = &self.speed_ilc else { return 1.0 };
        let n = f.len();
        if n < 2 || *ds <= 0.0 {
            return 1.0;
        }
        let x = s.rem_euclid(n as f64 * ds) / ds;
        let i = (x as usize) % n;
        let t = x - x.trunc();
        let v = (1.0 - t) * f[i] + t * f[(i + 1) % n];
        1.0 + self.ilc_weight.clamp(0.0, 1.0) * (v - 1.0)
    }

    fn ilc_at(&self, s: f64) -> f64 {
        let Some((ds, k)) = &self.ilc else { return 0.0 };
        let n = k.len();
        let x = s.rem_euclid(n as f64 * ds) / ds;
        let i = (x as usize) % n;
        let f = x - x.trunc();
        (1.0 - f) * k[i] + f * k[(i + 1) % n]
    }

    fn slip_k(&self, kappa: f64) -> f64 {
        match self.p.slip_right {
            Some(r) if kappa < 0.0 => r,
            _ => self.p.slip_per_ay,
        }
    }

    pub fn g_eff(&self, v: f64) -> f64 {
        self.g * self.g_table(v.abs())
    }

    pub fn reset(&mut self) {
        self.hint = None;
        self.delta = 0.0;
        self.v_cmd = 0.0;
    }

    pub fn gains(&self, v: f64) -> (f64, f64) {
        let v = v.abs().max(self.p.v_gain_floor);
        let w = (1.0 / (4.0 * self.p.tau)).min(v / self.p.l_min);
        (w * w / (v * v), 2.0 * self.p.zeta * w / v)
    }

    /// Changes the line to follow (its indices differ: the search hint is dropped).
    pub fn set_line(&mut self, line: Raceline) {
        self.line = line;
        self.hint = None;
    }

    pub fn step(&mut self, x: f64, y: f64, yaw: f64, v: f64, dt: f64) -> Out {
        let pr = self.line.project(x, y, self.hint);
        self.hint = Some(pr.i);
        let (s, e) = (pr.s, pr.e);
        let mut e_psi = wrap(yaw - pr.psi);
        let vv = v.max(0.0);
        let pre = self.p.ff_preview.unwrap_or(self.p.tau);
        let mut k_ff = self.line.at(s + vv * pre, Field::Kappa);
        let slip_any = self.p.slip_per_ay != 0.0 || self.p.slip_right.is_some_and(|r| r != 0.0);
        if self.p.slip_ff != 0.0 && slip_any {
            let (sp, h) = (s + vv * pre, 0.25);
            let k0 = self.line.at(sp, Field::Kappa);
            let dk = (self.line.at(sp + h, Field::Kappa) - self.line.at(sp - h, Field::Kappa)) / (2.0 * h);
            k_ff += self.p.slip_ff * self.slip_k(k0) * vv * vv * dk;
        }
        if self.ilc_weight > 0.0 && self.ilc.as_ref().is_some_and(|(_, k)| k.len() > 1) {
            let s_ilc = self.ilc_s_override.unwrap_or(s);
            k_ff += self.ilc_weight * self.ilc_at(s_ilc + vv * pre);
        }
        if slip_any || self.p.slip_offset != 0.0 {
            let kl = self.line.at(s, Field::Kappa);
            e_psi = wrap(e_psi + self.p.slip_offset - self.slip_k(kl) * vv * vv * kl);
        }
        let (k_e, k_psi) = self.gains(vv);
        let k_cmd = k_ff - k_e * e - k_psi * e_psi;
        let g_eff = self.g_eff(vv) * if k_cmd < 0.0 { self.p.g_right } else { 1.0 };
        let d_raw = (self.p.l * k_cmd / g_eff).atan();
        let d_lim = d_raw.max(-self.p.steer_max_right).min(self.p.steer_max_left);
        let step = self.p.steer_rate * dt;
        self.delta += (d_lim - self.delta).clamp(-step, step);
        let ahead = vv.max(self.p.v_min_cmd) * self.p.speed_preview;
        let v_plan = self.line.at(s + ahead, Field::V) * self.speed_factor_at(self.ilc_s_override.unwrap_or(s) + ahead);
        // a plan that stops (the A* planner blocked) is followed to a stop: no v_min_cmd floor then
        let v_tgt = if v_plan < 0.05 { 0.0 } else { (self.p.speed_scale * v_plan).max(self.p.v_min_cmd).min(self.p.v_max) };
        let dv = v_tgt - self.v_cmd;
        self.v_cmd += dv.max(-self.p.decel * dt).min(self.p.accel * dt);
        Out {
            delta: self.delta,
            delta_raw: d_raw,
            v_cmd: self.v_cmd,
            v_tgt,
            e,
            e_psi,
            kappa_ff: k_ff,
            kappa_cmd: k_cmd,
            s,
            i: pr.i,
            k_e,
            k_psi,
            saturated: (d_lim - d_raw).abs() > 1e-6,
            g_eff,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle(r: f64, n: usize) -> Raceline {
        let (mut x, mut y) = (vec![], vec![]);
        for i in 0..n {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            x.push(r * a.cos());
            y.push(r * a.sin());
        }
        Raceline::new(x, y, vec![1.0 / r; n], vec![3.0; n], true)
    }

    #[test]
    fn on_a_circle_the_feed_forward_is_the_geometric_steering() {
        let mut c = FFController::new(circle(5.0, 400), Params { l: 0.33, steer_rate: 1e6, ..Default::default() }, 1.0);
        // on the line, heading along it (counter-clockwise)
        let o = c.step(5.0, 0.0, std::f64::consts::FRAC_PI_2, 2.0, 0.02);
        assert!(o.e.abs() < 1e-3 && o.e_psi.abs() < 0.02, "{o:?}");
        assert!((o.delta - (0.33f64 / 5.0).atan()).abs() < 0.01, "{}", o.delta);
        // left of the line (inside the circle): steer right
        let mut c2 = FFController::new(circle(5.0, 400), Params { steer_rate: 1e6, ..Default::default() }, 1.0);
        let o2 = c2.step(4.8, 0.0, std::f64::consts::FRAC_PI_2, 2.0, 0.02);
        assert!(o2.e > 0.1 && o2.delta < o.delta, "{o2:?}");
    }

    #[test]
    fn g_table_flat_below_extrapolated_above() {
        let mut c = FFController::new(circle(5.0, 100), Params::default(), 1.0);
        c.set_g_table(&[1.5, 2.25, 6.0], &[0.8, 0.74, 0.47]);
        assert_eq!(c.g_table(1.0), 0.8);
        assert!((c.g_table(2.25) - 0.74).abs() < 1e-12);
        assert!((c.g_table(6.5) - (0.47 + (0.47 - 0.74) / 3.75 * 0.5)).abs() < 1e-12);
        assert_eq!(c.g_table(100.0), 0.4);
    }

    #[test]
    fn ilc_s_override_and_weight_scale_feed_forward() {
        let mut c = FFController::new(circle(5.0, 400), Params { l: 0.33, ff_preview: Some(0.0), steer_rate: 1e6, ..Default::default() }, 1.0);
        // 10 bins of 1.0 m: bin 5 has +0.20 1/m, all others 0
        let mut tbl = vec![0.0; 10];
        tbl[5] = 0.20;
        c.ilc = Some((1.0, tbl));
        c.ilc_s_override = Some(5.0);
        c.ilc_weight = 1.0;
        let o_full = c.step(5.0, 0.0, std::f64::consts::FRAC_PI_2, 2.0, 0.02);
        c.ilc_weight = 0.5;
        let o_half = c.step(5.0, 0.0, std::f64::consts::FRAC_PI_2, 2.0, 0.02);
        c.ilc_weight = 0.0;
        let o_zero = c.step(5.0, 0.0, std::f64::consts::FRAC_PI_2, 2.0, 0.02);
        assert!((o_full.kappa_ff - o_zero.kappa_ff - 0.20).abs() < 1e-9);
        assert!((o_half.kappa_ff - o_zero.kappa_ff - 0.10).abs() < 1e-9);
    }
}
