//! Signed distance + normal field of closed track-boundary curves (locest_ros/curvefield.py): d > 0 on the track
//! side, < 0 behind the wall face; the normal of the nearest curve sample points into the track. 1 cm grid, distance
//! to the curve line (the along-curve part up to half a sample spacing removed), bilinear d, nearest-cell normal.

use std::path::Path;

pub struct CurveField {
    pub curves: Vec<Vec<(f64, f64)>>,
    pub res: f64,
    pub max_dist: f64,
    pub ox: f64,
    pub oy: f64,
    pub w: usize,
    pub h: usize,
    d: Vec<f32>,
    nx: Vec<f32>,
    ny: Vec<f32>,
}

const FAR: f64 = 1e12;

/// 1D squared distance transform with the index of the winning site.
fn dt1(f: &[f64], v: &mut [usize], z: &mut [f64], out: &mut [f64], arg: &mut [usize]) {
    let n = f.len();
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        let fq = f[q] + (q * q) as f64;
        let mut s;
        loop {
            let p = v[k];
            s = (fq - (f[p] + (p * p) as f64)) / (2.0 * (q - p) as f64);
            if s <= z[k] {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f64::INFINITY;
    }
    let mut k = 0usize;
    for q in 0..n {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let dq = q as f64 - v[k] as f64;
        out[q] = dq * dq + f[v[k]];
        arg[q] = v[k];
    }
}

fn tangents(c: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let n = c.len();
    (0..n)
        .map(|i| {
            let (a, b) = (c[(i + n - 1) % n], c[(i + 1) % n]);
            let (tx, ty) = (b.0 - a.0, b.1 - a.1);
            let l = tx.hypot(ty).max(1e-12);
            (tx / l, ty / l)
        })
        .collect()
}

impl CurveField {
    pub fn load(path: &Path) -> Result<Self, String> {
        let z = unicorn_mapper::npz::read(path)?;
        let n = z.get("n").map(|a| a.scalar() as usize).ok_or("no n")?;
        let curves: Vec<Vec<(f64, f64)>> = (0..n).map(|i| z.get(&format!("c{i}")).map(|a| a.xy()).ok_or(format!("no c{i}"))).collect::<Result<_, _>>()?;
        let res = z.get("res").map_or(0.01, |a| a.scalar());
        Ok(Self::build(curves, res, 1.0, 1.0))
    }

    pub fn build(curves: Vec<Vec<(f64, f64)>>, res: f64, max_dist: f64, pad: f64) -> Self {
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        let mut pts = vec![];
        let mut nrm = vec![];
        let mut tg = vec![];
        let mut segs = vec![];
        for c in &curves {
            for &(x, y) in c {
                (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
            }
            let t = tangents(c);
            pts.extend_from_slice(c);
            nrm.extend(t.iter().map(|&(tx, ty)| (-ty, tx)));
            tg.extend(t);
            segs.extend(c.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)));
        }
        segs.sort_by(f64::total_cmp);
        let half = if segs.is_empty() {
            0.005
        } else if segs.len() % 2 == 1 {
            0.5 * segs[segs.len() / 2]
        } else {
            0.25 * (segs[segs.len() / 2 - 1] + segs[segs.len() / 2])
        };
        let (ox, oy) = (x0 - pad, y0 - pad);
        let w = ((x1 + pad - ox) / res) as usize + 2;
        let h = ((y1 + pad - oy) / res) as usize + 2;
        // the nearest curve sample of every cell: exact distance transform over the samples rastered into cells (the
        // sample nearest each cell's centre represents it), then distance / sign / normal from that sample
        let mut site = vec![usize::MAX; w * h];
        for (i, &(x, y)) in pts.iter().enumerate() {
            let (c, r) = (((x - ox) / res).floor() as usize, ((y - oy) / res).floor() as usize);
            if c < w && r < h {
                let k = r * w + c;
                let (cx, cy) = (ox + (c as f64 + 0.5) * res, oy + (r as f64 + 0.5) * res);
                if site[k] == usize::MAX || (x - cx).hypot(y - cy) < (pts[site[k]].0 - cx).hypot(pts[site[k]].1 - cy) {
                    site[k] = i;
                }
            }
        }
        let n = w.max(h);
        let (mut v, mut z, mut f, mut o, mut arg) = (vec![0usize; n], vec![0.0; n + 1], vec![0.0; n], vec![0.0; n], vec![0usize; n]);
        let mut colv = vec![0.0f64; w * h];
        let mut colarg = vec![0usize; w * h]; // row of the nearest site in the column
        for c in 0..w {
            for r in 0..h {
                f[r] = if site[r * w + c] != usize::MAX { 0.0 } else { FAR };
            }
            dt1(&f[..h], &mut v[..h], &mut z[..h + 1], &mut o[..h], &mut arg[..h]);
            for r in 0..h {
                colv[r * w + c] = o[r];
                colarg[r * w + c] = arg[r];
            }
        }
        let mut near = vec![usize::MAX; w * h];
        for r in 0..h {
            f[..w].copy_from_slice(&colv[r * w..(r + 1) * w]);
            dt1(&f[..w], &mut v[..w], &mut z[..w + 1], &mut o[..w], &mut arg[..w]);
            for c in 0..w {
                let cc = arg[c];
                let rr = colarg[r * w + cc];
                near[r * w + c] = site[rr * w + cc];
            }
        }
        // exact nearest sample (curvefield.py's cKDTree) where the matcher can use the field (the widest gate is 0.6 m);
        // the rastered distance transform keeps the rest (clipped there anyway)
        let tree = crate::knn::Knn::new(pts.clone(), 0.05);
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
        let rows_per = h.div_ceil(threads);
        std::thread::scope(|sc| {
            for (ci, chunk) in near.chunks_mut(rows_per * w).enumerate() {
                let (tree, pts) = (&tree, &pts);
                sc.spawn(move || {
                    for (k, n) in chunk.iter_mut().enumerate() {
                        if *n == usize::MAX {
                            continue;
                        }
                        let (r, c) = (ci * rows_per + k / w, k % w);
                        let (gx, gy) = (ox + (c as f64 + 0.5) * res, oy + (r as f64 + 0.5) * res);
                        if (gx - pts[*n].0).hypot(gy - pts[*n].1) < 0.7 {
                            *n = tree.nearest(gx, gy).0;
                        }
                    }
                });
            }
        });
        let mut d = vec![max_dist as f32; w * h];
        let mut nx = vec![0.0f32; w * h];
        let mut ny = vec![0.0f32; w * h];
        for r in 0..h {
            let gy = oy + (r as f64 + 0.5) * res;
            for c in 0..w {
                let i = near[r * w + c];
                if i == usize::MAX {
                    continue;
                }
                let gx = ox + (c as f64 + 0.5) * res;
                let (px, py) = pts[i];
                let (dx, dy) = (gx - px, gy - py);
                let dist2 = dx * dx + dy * dy;
                let along = (dx * tg[i].0 + dy * tg[i].1).abs().min(half);
                let dist = (dist2 - along * along).max(0.0).sqrt();
                let sg = dx * nrm[i].0 + dy * nrm[i].1;
                let sgn = if sg < 0.0 { -1.0 } else { 1.0 };
                d[r * w + c] = (sgn * dist).clamp(-max_dist, max_dist) as f32;
                nx[r * w + c] = nrm[i].0 as f32;
                ny[r * w + c] = nrm[i].1 as f32;
            }
        }
        Self { curves, res, max_dist, ox, oy, w, h, d, nx, ny }
    }

    /// (d, nx, ny) at (x, y): bilinear distance, the nearest cell's normal; outside: max_dist and no normal.
    #[inline]
    pub fn query(&self, x: f64, y: f64) -> (f64, f64, f64) {
        let u = (x - self.ox) / self.res - 0.5;
        let v = (y - self.oy) / self.res - 0.5;
        if !(u >= 0.0 && u < (self.w - 1) as f64 && v >= 0.0 && v < (self.h - 1) as f64) {
            return (self.max_dist, 0.0, 0.0);
        }
        let (c0, r0) = (u as usize, v as usize);
        let (fu, fv) = (u - c0 as f64, v - r0 as f64);
        let i = r0 * self.w + c0;
        let a = |k: usize| f64::from(self.d[k]);
        let d = (1.0 - fu) * (1.0 - fv) * a(i) + fu * (1.0 - fv) * a(i + 1) + (1.0 - fu) * fv * a(i + self.w) + fu * fv * a(i + self.w + 1);
        let (rr, cc) = ((v.round() as usize).min(self.h - 1), (u.round() as usize).min(self.w - 1));
        let k = rr * self.w + cc;
        (d, f64::from(self.nx[k]), f64::from(self.ny[k]))
    }

    pub fn lengths(&self) -> Vec<f64> {
        self.curves
            .iter()
            .map(|c| (0..c.len()).map(|i| (c[(i + 1) % c.len()].0 - c[i].0).hypot(c[(i + 1) % c.len()].1 - c[i].1)).sum())
            .collect()
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn signed_distance_of_a_circle() {
        // CCW circle r = 2: the track is on the left = inside
        let c: Vec<(f64, f64)> = (0..1257).map(|i| {
            let a = i as f64 / 1257.0 * std::f64::consts::TAU;
            (2.0 * a.cos(), 2.0 * a.sin())
        }).collect();
        let f = super::CurveField::build(vec![c], 0.01, 1.0, 1.0);
        let (d, nx, ny) = f.query(1.5, 0.0);
        assert!((d - 0.5).abs() < 0.006, "{d}");
        assert!(nx < -0.99 && ny.abs() < 0.05, "into the track: {nx} {ny}");
        let (d, _, _) = f.query(2.3, 0.0);
        assert!((d + 0.3).abs() < 0.006, "behind the wall: {d}");
        assert_eq!(f.query(0.0, 0.0).0, 1.0, "clipped at 1 m");
    }
}
