//! Path tracker: curvature feed-forward plus lateral and heading feedback, with gains
//! from pole placement on the kinematic error model. There are no tuned gains.
//!
//! The error model (e.g. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., §3.2;
//! kinematic path-tracking form) is `ė = v sin e_ψ`, `ė_ψ = v (κ − κ_ref)`. The control
//! `κ = κ_ref − k_e e − k_ψ sin e_ψ` with `k_e = ω²/v²`, `k_ψ = 2ζω/v` gives
//! `ë + 2ζω ė + ω² e = 0`. The choices:
//! - `ζ = 1`, critical damping (no overshoot, the conventional choice);
//! - `ω = 1/τ`, with `τ` the physical lag from command to lateral motion
//!   ([`Physical::lookahead_time`]: steering delay + slew + tyre lag). The loop is no
//!   faster than the car can respond.
//!
//! The feed-forward curvature is read at the point the car reaches after that lag. The
//! steering for the commanded curvature includes the understeer gradient and is limited
//! to the friction limit ([`Physical::steer_for`]).

use crate::lattice::Sample;
use crate::physics::Physical;
use unicorn_core::math::wrap_angle;

/// Steering to follow `path` (ordered `[x, y]` samples with path curvature `k`).
pub fn steer_on_path(
    p: &Physical,
    path: &[Sample],
    curv: &[f64],
    x: f64,
    y: f64,
    yaw: f64,
    v: f64,
) -> f64 {
    if path.len() < 2 {
        return 0.0;
    }
    // Nearest segment (the path starts near the car; search its first part).
    let lim = path.len().min(60);
    let (mut best, mut bi, mut bt) = (f64::INFINITY, 0usize, 0.0);
    for i in 0..lim.min(path.len() - 1) {
        let (a, b) = (&path[i], &path[i + 1]);
        let (sx, sy) = (b.x - a.x, b.y - a.y);
        let l2 = (sx * sx + sy * sy).max(1e-12);
        let t = (((x - a.x) * sx + (y - a.y) * sy) / l2).clamp(0.0, 1.0);
        let (px, py) = (a.x + t * sx, a.y + t * sy);
        let d = (x - px).powi(2) + (y - py).powi(2);
        if d < best {
            best = d;
            bi = i;
            bt = t;
        }
    }
    let (a, b) = (&path[bi], &path[bi + 1]);
    let (sx, sy) = (b.x - a.x, b.y - a.y);
    let l = sx.hypot(sy).max(1e-9);
    let e = (sx * (y - a.y) - sy * (x - a.x)) / l;
    let e_psi = wrap_angle(yaw - sy.atan2(sx));
    // Feed-forward curvature one lag ahead along the path.
    let tau = p.lookahead_time(v);
    let mut ahead = v.max(0.5) * tau + bt * l;
    let mut j = bi;
    while j + 1 < path.len() {
        let seg = (path[j + 1].x - path[j].x).hypot(path[j + 1].y - path[j].y);
        if ahead <= seg {
            break;
        }
        ahead -= seg;
        j += 1;
    }
    let k_ff = curv.get(j).copied().unwrap_or(0.0);
    control(p, k_ff, e, e_psi, v, tau)
}

/// Steering for the error state relative to a reference with curvature `k_ff`.
pub fn control(p: &Physical, k_ff: f64, e: f64, e_psi: f64, v: f64, tau: f64) -> f64 {
    let v = v.max(0.5);
    let w = 1.0 / tau;
    let k = k_ff - (w * w / (v * v)) * e - (2.0 * w / v) * e_psi.sin();
    p.steer_for(k, v)
}

/// Curvature of a sampled polyline (three-point circle), one value per sample.
pub fn curvatures(path: &[Sample]) -> Vec<f64> {
    let n = path.len();
    let mut k = vec![0.0; n];
    for i in 1..n.saturating_sub(1) {
        let (a, b, c) = (&path[i - 1], &path[i], &path[i + 1]);
        let (abx, aby) = (b.x - a.x, b.y - a.y);
        let (bcx, bcy) = (c.x - b.x, c.y - b.y);
        let (acx, acy) = (c.x - a.x, c.y - a.y);
        let cross = abx * bcy - aby * bcx;
        let den = (abx.hypot(aby) * bcx.hypot(bcy) * acx.hypot(acy)).max(1e-9);
        k[i] = 2.0 * cross / den;
    }
    if n > 2 {
        k[0] = k[1];
        k[n - 1] = k[n - 2];
    }
    k
}

#[cfg(test)]
mod tests {
    use super::*;
    use unicorn_sim::VehicleParams;

    #[test]
    fn steers_back_towards_the_path() {
        let p = Physical::new(&VehicleParams::default(), 0.02, 0.27);
        let path: Vec<Sample> = (0..50)
            .map(|i| Sample {
                x: i as f64 * 0.2,
                ..Default::default()
            })
            .collect();
        let k = curvatures(&path);
        // Left of a straight path, aligned: steer right. Right of it: steer left.
        assert!(steer_on_path(&p, &path, &k, 1.0, 0.3, 0.0, 5.0) < 0.0);
        assert!(steer_on_path(&p, &path, &k, 1.0, -0.3, 0.0, 5.0) > 0.0);
        assert!(steer_on_path(&p, &path, &k, 1.0, 0.0, 0.0, 5.0).abs() < 1e-9);
    }
}
