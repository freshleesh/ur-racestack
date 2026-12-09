//! Step 2 (curvemap/refine.py): every curve sample moved to the median signed offset of the scan hits on its face
//! (within ±band, beam hitting the face from the track side), pooled along the curve; samples without enough hits
//! stay; then smoothed again.

use crate::curves::{gauss_wrap, normals, orient_like, smooth_closed, Curve};
use crate::index::GridIndex;

#[derive(Debug, Clone)]
pub struct Params {
    pub band: f64,
    pub sigma: f64,
    pub min_hits: f64,
    pub iters: usize,
    pub smooth: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { band: 0.15, sigma: 0.08, min_hits: 30.0, iters: 3, smooth: 0.004 }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Stats {
    pub cover: f64,
    pub shift_med: f64,
    pub shift_p95: f64,
    pub resid_med: f64,
    pub n: usize,
}

fn pct(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    let x = q * (v.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x - x.floor());
    if i + 1 < v.len() {
        v[i] * (1.0 - f) + v[i + 1] * f
    } else {
        v[i]
    }
}

/// One pass. `m`: scan points [x, y, laser x, laser y] in the map.
pub fn refine_once(curves: &[Curve], m: &[[f64; 4]], band: f64, p: &Params) -> (Vec<Curve>, Vec<Stats>) {
    let mut all: Vec<(f64, f64)> = vec![];
    let mut nrm: Vec<(f64, f64)> = vec![];
    let mut owner: Vec<(usize, usize)> = vec![];
    for (ci, c) in curves.iter().enumerate() {
        all.extend_from_slice(c);
        nrm.extend(normals(c));
        owner.extend((0..c.len()).map(|k| (ci, k)));
    }
    let idx = GridIndex::new(&all, 0.1);
    // per curve, per sample: the offsets of the points that project onto it
    let mut offs: Vec<Vec<Vec<f64>>> = curves.iter().map(|c| vec![vec![]; c.len()]).collect();
    for q in m {
        let Some((j, _)) = idx.nearest(q[0], q[1], band + 0.03) else { continue };
        let (s, n) = (all[j], nrm[j]);
        let (dx, dy) = (q[0] - s.0, q[1] - s.1);
        let off = dx * n.0 + dy * n.1;
        let (ux, uy) = (q[2] - q[0], q[3] - q[1]);
        let cs = (ux * n.0 + uy * n.1) / ux.hypot(uy).max(1e-6);
        let lat = (dx * n.1 - dy * n.0).abs();
        if off.abs() < band && cs > 0.2 && lat < 0.02 {
            let (ci, k) = owner[j];
            offs[ci][k].push(off);
        }
    }
    let mut out = vec![];
    let mut stats = vec![];
    for (ci, c) in curves.iter().enumerate() {
        let nc = c.len();
        let mut med = vec![0.0; nc];
        let mut cnt = vec![0.0; nc];
        for k in 0..nc {
            let v = &mut offs[ci][k];
            if !v.is_empty() {
                v.sort_by(f64::total_cmp);
                med[k] = v[v.len() / 2];
                cnt[k] = v.len() as f64;
            }
        }
        let sg = p.sigma / 0.01;
        let wgt: Vec<f64> = cnt.iter().map(|&c| c.min(20.0)).collect();
        let num = gauss_wrap(&med.iter().zip(&wgt).map(|(a, b)| a * b).collect::<Vec<_>>(), sg);
        let den = gauss_wrap(&wgt, sg);
        let sup: Vec<f64> = den.iter().map(|d| d * (2.0 * std::f64::consts::PI).sqrt() * sg).collect();
        let shift: Vec<f64> = (0..nc).map(|k| if sup[k] >= p.min_hits { num[k] / den[k].max(1e-9) } else { 0.0 }).collect();
        let shift = gauss_wrap(&shift, sg / 2.0);
        let nn = normals(c);
        let moved: Curve = (0..nc).map(|k| (c[k].0 + shift[k] * nn[k].0, c[k].1 + shift[k] * nn[k].1)).collect();
        let d = orient_like(smooth_closed(&moved, Some(nc as f64 / 2.0 * p.smooth * p.smooth), 0.01), c);
        let hit: Vec<usize> = (0..nc).filter(|&k| sup[k] >= p.min_hits).collect();
        let mut sh: Vec<f64> = hit.iter().map(|&k| shift[k].abs()).collect();
        let mut res: Vec<f64> = (0..nc).flat_map(|k| offs[ci][k].iter().map(|o| (o - shift[k]).abs()).collect::<Vec<_>>()).collect();
        stats.push(Stats {
            cover: hit.len() as f64 / nc.max(1) as f64,
            shift_med: pct(&mut sh.clone(), 0.5),
            shift_p95: pct(&mut sh, 0.95),
            resid_med: pct(&mut res, 0.5),
            n: offs[ci].iter().map(Vec::len).sum(),
        });
        out.push(d);
    }
    (out, stats)
}

/// `iters` passes; the band narrows to min(band, 0.08) after the first.
pub fn refine(mut curves: Vec<Curve>, m: &[[f64; 4]], p: &Params, log: &mut dyn FnMut(usize, usize, &Stats)) -> Vec<Curve> {
    for it in 0..p.iters {
        let band = if it == 0 { p.band } else { p.band.min(0.08) };
        let (c, st) = refine_once(&curves, m, band, p);
        for (i, s) in st.iter().enumerate() {
            log(it, i, s);
        }
        curves = c;
    }
    curves
}
