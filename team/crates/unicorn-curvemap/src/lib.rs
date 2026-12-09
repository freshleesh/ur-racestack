//! Track boundaries as closed curves (Rust port of tools/loc_data/curvemap, 2026-12-09): the map locest localizes on.
//!
//! - [`extract`]: the free region the car drove in (cell map, small gaps closed) -> its boundary curves = the wall faces
//!   seen from the track, as periodic smoothing splines resampled every 1 cm (track on the left of each curve).
//! - [`refine`]: every curve sample moved to the median of the scan hits on its face (beam from the track side).
//! - [`deloop`]: small self-intersection loops cut out.
//! - [`io`]: curves.npz (as locest reads it) and a wall grid (pgm/yaml: between the curves free, the curves occupied,
//!   the rest unknown).

pub mod curves;
pub mod deloop;
pub mod extract;
pub mod index;
pub mod io;
pub mod refine;


use curves::Curve;

/// The whole curve step on a mapper's result: extract -> refine -> deloop. `traj`: positions driven (a subsample is
/// enough), `mpts`: placed scan points (Mapper::placed_points). `log` gets progress lines.
pub fn curves_of(cells: &[(f64, f64)], res: f64, traj: &[(f64, f64)], mpts: &[[f64; 4]], ep: &extract::Params, rp: &refine::Params, log: &mut dyn FnMut(String)) -> Vec<Curve> {
    let ex = extract::extract(cells, res, traj, ep);
    log(format!("track region {:.1} m², {:.1} % of the trajectory inside", ex.area, 100.0 * ex.inside));
    for (c, o) in ex.curves.iter().zip(&ex.outer) {
        log(format!("  {} {:.2} m", if *o { "outer" } else { "hole " }, c.len() as f64 * 0.01));
    }
    let curves = refine::refine(ex.curves, mpts, rp, &mut |it, i, s| {
        log(format!(
            "refine {it} c{i}: cover {:.0} %  |shift| med {:.1} p95 {:.1} cm  residual med {:.2} cm  pts {}",
            100.0 * s.cover,
            100.0 * s.shift_med,
            100.0 * s.shift_p95,
            100.0 * s.resid_med,
            s.n
        ))
    });
    curves
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            let (d, r) = deloop::deloop(c);
            if r > 0 {
                log(format!("deloop c{i}: {:.2} m of loops removed", r as f64 * 0.01));
            }
            d
        })
        .collect()
}

