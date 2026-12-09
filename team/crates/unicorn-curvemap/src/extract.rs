//! Step 1 (curvemap/extract.py): the free region the car drove in -> its boundary curves.

use crate::curves::{signed_area, smooth_closed, Curve};
use std::collections::VecDeque;
use unicorn_globalplan::contours::find_contours_ccomp;
use unicorn_globalplan::image_ops::Gray;

#[derive(Debug, Clone)]
pub struct Params {
    /// gaps in the walls up to 2·close_cells cells are closed
    pub close_cells: usize,
    /// boundaries shorter than this are dropped [m] (specks; the 12-07 map dropped two < 2 m by hand)
    pub min_len: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { close_cells: 2, min_len: 2.0 }
    }
}

pub struct Extracted {
    pub curves: Vec<Curve>,
    pub outer: Vec<bool>,
    /// free area of the track region [m²] and the share of trajectory points inside it
    pub area: f64,
    pub inside: f64,
}

/// Square max (dilate) or min (erode, outside = free) filter of half width `r`, separable.
fn morph(img: &[bool], w: usize, h: usize, r: usize, dilate: bool) -> Vec<bool> {
    let mut tmp = vec![false; w * h];
    let mut out = vec![false; w * h];
    let pick = |vals: &mut dyn Iterator<Item = bool>| {
        if dilate {
            vals.fold(false, |a, v| a || v)
        } else {
            vals.fold(true, |a, v| a && v)
        }
    };
    for y in 0..h {
        for x in 0..w {
            let (a, b) = (x as i64 - r as i64, x as i64 + r as i64);
            tmp[y * w + x] = pick(&mut (a..=b).map(|i| if i < 0 || i >= w as i64 { false } else { img[y * w + i as usize] }));
        }
    }
    for y in 0..h {
        for x in 0..w {
            let (a, b) = (y as i64 - r as i64, y as i64 + r as i64);
            out[y * w + x] = pick(&mut (a..=b).map(|j| if j < 0 || j >= h as i64 { false } else { tmp[j as usize * w + x] }));
        }
    }
    out
}

/// `cells`: occupied cell centres of the mapper's map; `traj`: positions the car drove through.
pub fn extract(cells: &[(f64, f64)], res: f64, traj: &[(f64, f64)], p: &Params) -> Extracted {
    let (mut minx, mut miny, mut maxx, mut maxy) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for &(x, y) in cells {
        (minx, miny, maxx, maxy) = (minx.min(x), miny.min(y), maxx.max(x), maxy.max(y));
    }
    // grid on the cell centres (extract.py's origin min - 0.5 m with floor put each cell half a cell off)
    let (ox, oy) = (minx - 0.5 - 0.5 * res, miny - 0.5 - 0.5 * res);
    let w = ((maxx - ox) / res).floor() as usize + 40;
    let h = ((maxy - oy) / res).floor() as usize + 40;
    let mut occ = vec![false; w * h];
    for &(x, y) in cells {
        let (c, r) = (((x - ox) / res).floor() as usize, ((y - oy) / res).floor() as usize);
        if c < w && r < h {
            occ[r * w + c] = true;
        }
    }
    if p.close_cells > 0 {
        let closed = morph(&morph(&occ, w, h, p.close_cells, true), w, h, p.close_cells, false);
        for i in 0..w * h {
            occ[i] |= closed[i];
        }
    }
    // free regions (4-connected); the track = the one most trajectory points lie in
    let mut lab = vec![0u32; w * h];
    let mut n_lab = 0u32;
    for start in 0..w * h {
        if occ[start] || lab[start] != 0 {
            continue;
        }
        n_lab += 1;
        lab[start] = n_lab;
        let mut q = VecDeque::from([start]);
        while let Some(i) = q.pop_front() {
            let (x, y) = (i % w, i / w);
            let nb = [(x > 0).then(|| i - 1), (x + 1 < w).then(|| i + 1), (y > 0).then(|| i - w), (y + 1 < h).then(|| i + w)];
            for j in nb.into_iter().flatten() {
                if !occ[j] && lab[j] == 0 {
                    lab[j] = n_lab;
                    q.push_back(j);
                }
            }
        }
    }
    let mut cnt = vec![0usize; n_lab as usize + 1];
    for &(x, y) in traj {
        let (c, r) = (((x - ox) / res).floor(), ((y - oy) / res).floor());
        if c >= 0.0 && r >= 0.0 && (c as usize) < w && (r as usize) < h {
            cnt[lab[r as usize * w + c as usize] as usize] += 1;
        }
    }
    let tid = (1..cnt.len()).max_by_key(|&i| cnt[i]).unwrap_or(1) as u32;
    let area = lab.iter().filter(|&&l| l == tid).count() as f64 * res * res;
    let inside = cnt.get(tid as usize).copied().unwrap_or(0) as f64 / traj.len().max(1) as f64;
    // boundary of the track region at sub-cell level: 4x upsampled, contours with holes (cv2 RETR_CCOMP)
    let up = 4usize;
    let mut big = Gray::zeros(h * up, w * up);
    for r in 0..h * up {
        for c in 0..w * up {
            if lab[(r / up) * w + c / up] == tid {
                big.data[r * w * up + c] = 1;
            }
        }
    }
    let mut curves = vec![];
    let mut outer = vec![];
    for ct in find_contours_ccomp(&big) {
        let pts: Curve = ct.points.iter().map(|q| (ox + (f64::from(q[0]) + 0.5) / up as f64 * res, oy + (f64::from(q[1]) + 0.5) / up as f64 * res)).collect();
        let n = pts.len();
        let per: f64 = (0..n).map(|i| (pts[(i + 1) % n].0 - pts[i].0).hypot(pts[(i + 1) % n].1 - pts[i].1)).sum();
        if per < p.min_len {
            continue;
        }
        let mut d = smooth_closed(&pts, None, 0.01);
        let is_outer = ct.parent < 0;
        // track (free) on the left: the outer boundary runs counter-clockwise, holes clockwise
        if (signed_area(&d) > 0.0) != is_outer {
            d.reverse();
        }
        curves.push(d);
        outer.push(is_outer);
    }
    Extracted { curves, outer, area, inside }
}
