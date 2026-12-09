//! Distance field of occupied cells for scan matching (as tools/loc_data/locest/field.py `DistanceField.from_cells`):
//! exact Euclidean distance transform clipped at `max_dist`, central-difference gradients (`np.gradient`), bilinear
//! lookup of both, `max_dist` and a zero gradient outside the grid.

pub struct DistanceField {
    pub res: f64,
    pub ox: f64,
    pub oy: f64,
    pub w: usize,
    pub h: usize,
    pub max_dist: f64,
    d: Vec<f32>,
    gx: Vec<f32>,
    gy: Vec<f32>,
}

/// Squared distance [cells²] of a cell without any occupied cell (finite, so the envelope arithmetic stays exact).
const FAR: f64 = 1e12;

/// 1D squared distance transform (Felzenszwalb & Huttenlocher) of `f` (0 at sites, FAR elsewhere).
fn dt1(f: &[f64], v: &mut [usize], z: &mut [f64], out: &mut [f64]) {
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
                k -= 1; // z[0] = -inf: never below 0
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
    }
}

impl DistanceField {
    /// From occupied cell centres (any order); the grid spans them with 2 m (80 cells at 2.5 cm) of margin.
    pub fn from_cells(cells: &[(f64, f64)], res: f64, max_dist: f64) -> Self {
        let (mut minx, mut miny, mut maxx, mut maxy) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &(x, y) in cells {
            minx = minx.min(x);
            miny = miny.min(y);
            maxx = maxx.max(x);
            maxy = maxy.max(y);
        }
        if cells.is_empty() {
            (minx, miny, maxx, maxy) = (0.0, 0.0, 0.0, 0.0);
        }
        // grid aligned so each cell centre is a grid centre: field.py's `from_cells` (origin = min - 2 m, floor) puts
        // the occupied cell half a cell (1.25 cm) off in x and y (d = 2.1 cm at the cell's own centre, 2026-12-09)
        let (ox, oy) = (minx - 2.0 - 0.5 * res, miny - 2.0 - 0.5 * res);
        let w = ((maxx - ox) / res).floor() as usize + 80;
        let h = ((maxy - oy) / res).floor() as usize + 80;
        let mut occ = vec![false; w * h];
        for &(x, y) in cells {
            let c = ((x - ox) / res).floor() as usize;
            let r = ((y - oy) / res).floor() as usize;
            if c < w && r < h {
                occ[r * w + c] = true;
            }
        }
        Self::from_occupancy(&occ, w, h, res, ox, oy, max_dist)
    }

    /// From an occupancy grid (row 0 = y origin).
    pub fn from_occupancy(occ: &[bool], w: usize, h: usize, res: f64, ox: f64, oy: f64, max_dist: f64) -> Self {
        let n = w.max(h);
        let (mut v, mut z, mut f, mut o) = (vec![0usize; n], vec![0.0; n + 1], vec![0.0; n], vec![0.0; n]);
        // squared distances in cells: columns first, then rows
        let mut g = vec![0.0f64; w * h];
        for c in 0..w {
            for r in 0..h {
                f[r] = if occ[r * w + c] { 0.0 } else { FAR };
            }
            dt1(&f[..h], &mut v[..h], &mut z[..h + 1], &mut o[..h]);
            for r in 0..h {
                g[r * w + c] = o[r];
            }
        }
        let cap = (max_dist / res).powi(2);
        let mut d = vec![0.0f32; w * h];
        for r in 0..h {
            f[..w].copy_from_slice(&g[r * w..(r + 1) * w]);
            dt1(&f[..w], &mut v[..w], &mut z[..w + 1], &mut o[..w]);
            for c in 0..w {
                d[r * w + c] = (o[c].min(cap).sqrt() * res) as f32;
            }
        }
        // np.gradient: central inside, one-sided at the edges
        let grad = |i: usize, n: usize, at: &dyn Fn(usize) -> f32| -> f32 {
            if n < 2 {
                0.0
            } else if i == 0 {
                (at(1) - at(0)) / res as f32
            } else if i == n - 1 {
                (at(n - 1) - at(n - 2)) / res as f32
            } else {
                (at(i + 1) - at(i - 1)) / (2.0 * res as f32)
            }
        };
        let mut gx = vec![0.0f32; w * h];
        let mut gy = vec![0.0f32; w * h];
        for r in 0..h {
            for c in 0..w {
                gx[r * w + c] = grad(c, w, &|k| d[r * w + k]);
                gy[r * w + c] = grad(r, h, &|k| d[k * w + c]);
            }
        }
        Self { res, ox, oy, w, h, max_dist, d, gx, gy }
    }

    /// (distance, d/dx, d/dy) at (x, y).
    #[inline]
    pub fn query(&self, x: f64, y: f64) -> (f64, f64, f64) {
        let u = (x - self.ox) / self.res - 0.5;
        let v = (y - self.oy) / self.res - 0.5;
        if !(u >= 0.0 && u < (self.w - 1) as f64 && v >= 0.0 && v < (self.h - 1) as f64) {
            return (self.max_dist, 0.0, 0.0);
        }
        let (c0, r0) = (u as usize, v as usize);
        let (fu, fv) = ((u - c0 as f64) as f32, (v - r0 as f64) as f32);
        let i = r0 * self.w + c0;
        let bil = |a: &[f32]| -> f64 {
            f64::from((1.0 - fu) * (1.0 - fv) * a[i] + fu * (1.0 - fv) * a[i + 1] + (1.0 - fu) * fv * a[i + self.w] + fu * fv * a[i + self.w + 1])
        };
        (bil(&self.d), bil(&self.gx), bil(&self.gy))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_to_a_single_cell_and_its_gradient() {
        let f = DistanceField::from_cells(&[(0.0125, 0.0125)], 0.025, 1.0);
        assert!(f.query(0.0125, 0.0125).0 < 1e-6, "zero at the cell's own centre");
        let (d, gx, gy) = f.query(0.5125, 0.0125);
        assert!((d - 0.5).abs() < 0.01, "{d}");
        assert!((gx - 1.0).abs() < 0.05 && gy.abs() < 0.05, "{gx} {gy}");
        let (d, _, _) = f.query(0.3, 0.4);
        assert!((d - (0.3f64 - 0.0125).hypot(0.4 - 0.0125)).abs() < 0.01, "{d}");
        assert_eq!(f.query(1.5, 0.0).0, 1.0, "clipped");
        assert_eq!(f.query(100.0, 0.0).0, 1.0, "outside");
    }
}
