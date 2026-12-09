//! curvemap/deloop.py: cut small self-intersection loops out of a closed curve (two samples closer than `tol` but
//! more than `min_sep` samples apart along it, loops shorter than `max_loop`), largest first.

use crate::curves::{orient_like, smooth_closed, Curve};
use crate::index::GridIndex;

fn deloop_once(mut c: Curve, tol: f64, min_sep: usize, max_loop: f64, ds: f64) -> (Curve, usize) {
    let mut removed = 0;
    loop {
        let n = c.len();
        let pairs = GridIndex::new(&c, 0.05).pairs(tol);
        let best = pairs
            .iter()
            .map(|&(i, j)| (i, j, (j - i).min(n - (j - i))))
            .filter(|&(_, _, sep)| sep > min_sep && (sep as f64) * ds < max_loop)
            .max_by_key(|&(_, _, sep)| sep);
        let Some((a, b, _)) = best else { return (c, removed) };
        let keep: Vec<usize> = if b - a <= n - (b - a) { (0..=a).chain(b..n).collect() } else { (a..=b).collect() };
        removed += n - keep.len();
        c = keep.into_iter().map(|k| c[k]).collect();
    }
}

/// (curve, samples removed)
pub fn deloop(c: Curve) -> (Curve, usize) {
    let (d, r) = deloop_once(c, 0.012, 20, 1.5, 0.01);
    if r == 0 {
        return (d, 0);
    }
    let s = orient_like(smooth_closed(&d, Some(d.len() as f64 / 2.0 * 0.004 * 0.004), 0.01), &d);
    let (d2, r2) = deloop_once(s, 0.012, 20, 1.5, 0.01);
    (d2, r + r2)
}
