//! Trackers for the `Controller` slot. Each follows the [`crate::LocalPlan`] from the
//! planner.

pub mod map_l1;
pub mod mpc;
pub mod mppi;
pub mod pure_pursuit;
pub mod stanley;

pub use map_l1::MapL1;
pub use mpc::{Mpc, MpcParams};
pub use mppi::{Mppi, MppiModel, MppiParams};
pub use pure_pursuit::{PurePursuitCtl, PurePursuitParams};
pub use stanley::{Stanley, StanleyParams};

use unicorn_core::Wpnt;

/// Projects `(x, y)` onto the polyline `wpnts` near index `hint`. Returns
/// `(segment index, fraction along it, signed lateral error (left +), path heading)`.
pub(crate) fn project_on_plan(wpnts: &[Wpnt], x: f64, y: f64) -> Option<(usize, f64, f64, f64)> {
    if wpnts.len() < 2 {
        return None;
    }
    let mut best: Option<(usize, f64, f64, f64, f64)> = None;
    for i in 0..wpnts.len() - 1 {
        let (a, b) = (wpnts[i], wpnts[i + 1]);
        let (sx, sy) = (b.x_m - a.x_m, b.y_m - a.y_m);
        let l2 = sx * sx + sy * sy;
        if l2 <= 0.0 {
            continue;
        }
        let t = (((x - a.x_m) * sx + (y - a.y_m) * sy) / l2).clamp(0.0, 1.0);
        let (px, py) = (a.x_m + t * sx, a.y_m + t * sy);
        let dist2 = (x - px).powi(2) + (y - py).powi(2);
        if best.is_none_or(|b| dist2 < b.4) {
            let l = l2.sqrt();
            let lat = (-(x - a.x_m) * sy + (y - a.y_m) * sx) / l;
            best = Some((i, t, lat, sy.atan2(sx), dist2));
        }
    }
    best.map(|(i, t, lat, psi, _)| (i, t, lat, psi))
}
