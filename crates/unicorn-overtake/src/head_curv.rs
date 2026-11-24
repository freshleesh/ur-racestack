//! `trajectory_planning_helpers.calc_head_curv_num` for open paths.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn normalize_psi(psi: f64) -> f64 {
    let mut out = psi % TAU;
    if out >= PI {
        out -= TAU;
    } else if out < -PI {
        out += TAU;
    }
    out
}

/// Heading and curvature of an open path with a constant element length. Matches the original
/// with `is_closed=False`, default psi step sizes and the given curvature step sizes. These only
/// affect closed paths in the original, so they are not parameters here.
///
/// Returns `None` for fewer than two points, where the original raises or indexes out of range.
pub fn calc_head_curv_open(path: &[[f64; 2]], el_length: f64) -> Option<(Vec<f64>, Vec<f64>)> {
    let n = path.len();
    if n < 2 {
        return None;
    }
    let mut psi = vec![0.0; n];
    for i in 0..n {
        let (a, b) = if i == 0 {
            (path[0], path[1])
        } else if i == n - 1 {
            (path[n - 2], path[n - 1])
        } else {
            (path[i - 1], path[i + 1])
        };
        psi[i] = normalize_psi((b[1] - a[1]).atan2(b[0] - a[0]) - FRAC_PI_2);
    }
    let mut kappa = vec![0.0; n];
    kappa[0] = normalize_psi(psi[1] - psi[0]) / el_length;
    for i in 1..n - 1 {
        kappa[i] = normalize_psi(psi[i + 1] - psi[i - 1]) / (el_length + el_length);
    }
    kappa[n - 1] = normalize_psi(psi[n - 1] - psi[n - 2]) / el_length;
    Some((psi, kappa))
}
