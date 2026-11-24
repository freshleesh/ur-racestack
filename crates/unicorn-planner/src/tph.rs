//! `trajectory_planning_helpers.calc_head_curv_num` for the open-path case the planners use.
//!
//! Every caller passes `el_lengths = 0.1 * ones(n - 1)`, `is_closed=False`, and the
//! preview/review arguments only affect closed paths.

use crate::error::PlannerError;
use std::f64::consts::{PI, TAU};

/// `normalize_psi`: `sign(psi) * mod(|psi|, 2 pi)`, restricted to `[-pi, pi)`.
#[inline]
pub fn normalize_psi(psi: f64) -> f64 {
    let v = crate::np::np_sign(psi) * unicorn_core::math::py_mod(psi.abs(), TAU);
    if v >= PI {
        v - TAU
    } else if v < -PI {
        v + TAU
    } else {
        v
    }
}

/// Returns `(psi, kappa)`, with `psi = 0` meaning north, as in `tph`.
pub fn calc_head_curv_num(
    path: &[[f64; 2]],
    el_length: f64,
) -> Result<(Vec<f64>, Vec<f64>), PlannerError> {
    let n = path.len();
    if n < 2 {
        return Err(PlannerError::TooFewPoints {
            what: "calc_head_curv_num",
            need: 2,
            got: n,
        });
    }
    let heading =
        |a: [f64; 2], b: [f64; 2]| normalize_psi((b[1] - a[1]).atan2(b[0] - a[0]) - PI / 2.0);
    let mut psi = vec![0.0; n];
    psi[0] = heading(path[0], path[1]);
    for i in 1..n - 1 {
        psi[i] = heading(path[i - 1], path[i + 1]);
    }
    psi[n - 1] = heading(path[n - 2], path[n - 1]);

    let mut kappa = vec![0.0; n];
    kappa[0] = normalize_psi(psi[1] - psi[0]) / el_length;
    for i in 1..n - 1 {
        kappa[i] = normalize_psi(psi[i + 1] - psi[i - 1]) / (el_length + el_length);
    }
    kappa[n - 1] = normalize_psi(psi[n - 1] - psi[n - 2]) / el_length;
    Ok((psi, kappa))
}
