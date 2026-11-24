//! Cartesian/Frenet conversion (`frenet_conversion/frenet_converter.py`).

use crate::math::{np_argmin, np_clip, py_mod, wrap_angle};
use crate::spline::{CubicSpline, SplineError};
use std::f64::consts::FRAC_PI_2;

const ITER_MAX: usize = 3;

#[derive(Debug, Clone)]
pub struct FrenetConverter {
    x: Vec<f64>,
    y: Vec<f64>,
    psi: Option<Vec<f64>>,
    s: Vec<f64>,
    spline_x: CubicSpline,
    spline_y: CubicSpline,
    raceline_length: f64,
    waypoints_distance_m: f64,
}

impl FrenetConverter {
    pub fn new(x: &[f64], y: &[f64], psi: Option<&[f64]>) -> Result<Self, SplineError> {
        if x.len() != y.len() {
            return Err(SplineError::LengthMismatch(x.len(), y.len()));
        }
        if x.len() < 2 {
            return Err(SplineError::TooFewPoints(x.len()));
        }
        let mut s = Vec::with_capacity(x.len());
        s.push(0.0);
        for i in 1..x.len() {
            let dist = (x[i] - x[i - 1]).hypot(y[i] - y[i - 1]);
            s.push(s[i - 1] + dist);
        }
        let spline_x = CubicSpline::new(&s, x)?;
        let spline_y = CubicSpline::new(&s, y)?;
        let raceline_length = s[s.len() - 1];
        Ok(Self {
            x: x.to_vec(),
            y: y.to_vec(),
            psi: psi.map(<[f64]>::to_vec),
            waypoints_distance_m: raceline_length / (x.len() - 1) as f64,
            s,
            spline_x,
            spline_y,
            raceline_length,
        })
    }

    pub fn length(&self) -> f64 {
        self.raceline_length
    }

    pub fn closest_index(&self, x: f64, y: f64) -> usize {
        np_argmin(
            self.x
                .iter()
                .zip(&self.y)
                .map(|(wx, wy)| (x - wx).hypot(y - wy)),
        )
        .expect("constructor guarantees at least two waypoints")
    }

    pub fn approx_s(&self, x: f64, y: f64) -> f64 {
        self.s[self.closest_index(x, y)]
    }

    /// `(s, d)` by iterative perpendicular projection, seeded at the nearest waypoint.
    pub fn get_frenet(&self, x: f64, y: f64) -> (f64, f64) {
        self.get_frenet_seeded(x, y, self.approx_s(x, y))
    }

    pub fn get_frenet_seeded(&self, x: f64, y: f64, seed_s: f64) -> (f64, f64) {
        let limit = self.waypoints_distance_m / (2 * ITER_MAX) as f64;
        let mut s = seed_s;
        let (mut projection, mut d) = self.project(x, y, s);
        for _ in 0..ITER_MAX {
            let cand_s = py_mod(s + projection, self.raceline_length);
            let (cand_proj, cand_d) = self.project(x, y, cand_s);
            let cand_proj = np_clip(cand_proj, -limit, limit);
            if cand_proj.abs() <= projection.abs() {
                d = cand_d;
                s = cand_s;
                projection = cand_proj;
            }
        }
        (s, d)
    }

    /// Returns `(projection on tangent, signed lateral offset)`.
    fn project(&self, x: f64, y: f64, s: f64) -> (f64, f64) {
        let (tx, ty) = self.derivative(s);
        let norm = tx.hypot(ty);
        let (tx, ty) = (tx / norm, ty / norm);
        let vx = x - self.spline_x.eval(s);
        let vy = y - self.spline_y.eval(s);
        (tx * vx + ty * vy, -ty * vx + tx * vy)
    }

    /// `(dx/ds, dy/ds)`, with `s` wrapped onto the raceline.
    pub fn derivative(&self, s: f64) -> (f64, f64) {
        let s = py_mod(s, self.raceline_length);
        (self.spline_x.deriv(s), self.spline_y.deriv(s))
    }

    /// Frenet to Cartesian. As in the original, position uses the unwrapped `s`
    /// (extrapolating beyond the line ends) and only the heading wraps.
    pub fn get_cartesian(&self, s: f64, d: f64) -> (f64, f64) {
        let (dx, dy) = self.derivative(s);
        let psi = dy.atan2(dx);
        (
            self.spline_x.eval(s) + d * (psi + FRAC_PI_2).cos(),
            self.spline_y.eval(s) + d * (psi + FRAC_PI_2).sin(),
        )
    }

    /// `(s_dot, d_dot)` from body-frame velocities. `None` when constructed without headings.
    pub fn frenet_velocities(
        &self,
        closest_index: usize,
        vx: f64,
        vy: f64,
        theta: f64,
    ) -> Option<(f64, f64)> {
        let psi = self.psi.as_ref()?;
        let (sin, cos) = (theta - psi[closest_index]).sin_cos();
        Some((vx * cos - vy * sin, vx * sin + vy * cos))
    }

    /// Heading error between `yaw` and the track direction, in `[-pi, pi)`.
    pub fn e_psi(&self, x: f64, y: f64, yaw: f64) -> f64 {
        let (dx, dy) = self.derivative(self.approx_s(x, y));
        wrap_angle(yaw - dy.atan2(dx))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle() -> FrenetConverter {
        let n = 200;
        let (mut x, mut y) = (Vec::new(), Vec::new());
        for i in 0..=n {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            x.push(5.0 * a.cos());
            y.push(5.0 * a.sin());
        }
        FrenetConverter::new(&x, &y, None).unwrap()
    }

    #[test]
    fn frenet_round_trip_on_a_circle() {
        let f = circle();
        for &(s, d) in &[(3.0, 0.2), (10.0, -0.3), (20.0, 0.0)] {
            let (x, y) = f.get_cartesian(s, d);
            let (s2, d2) = f.get_frenet(x, y);
            assert!((s2 - s).abs() < 0.02, "s {s} -> {s2}");
            assert!((d2 - d).abs() < 0.02, "d {d} -> {d2}");
        }
    }

    #[test]
    fn left_of_travel_is_positive_d() {
        let f = circle();
        // Travelling counter-clockwise, the circle's centre is on the left.
        let (_, d) = f.get_frenet(4.0, 0.2);
        assert!(d > 0.0);
    }
}
