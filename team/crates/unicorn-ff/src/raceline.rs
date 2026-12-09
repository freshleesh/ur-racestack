//! A closed raceline (raceline.csv) or an open local path, with projection and interpolation along s.

#[derive(Debug, Clone)]
pub struct Raceline {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub kappa: Vec<f64>,
    pub v: Vec<f64>,
    /// heading from the geometry (gb_optimizer's psi is north = 0)
    pub psi: Vec<f64>,
    pub seg: Vec<f64>,
    pub s: Vec<f64>,
    pub length: f64,
    pub closed: bool,
}

/// Which array `at` interpolates.
#[derive(Debug, Clone, Copy)]
pub enum Field {
    X,
    Y,
    Kappa,
    V,
}

#[derive(Debug, Clone, Copy)]
pub struct Projection {
    pub i: usize,
    pub t: f64,
    pub s: f64,
    pub e: f64,
    pub psi: f64,
}

impl Raceline {
    /// raceline.csv with columns x_m, y_m, kappa_radpm, vx_mps (any order, header row).
    pub fn from_csv(path: &std::path::Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let head: Vec<String> = lines.next().ok_or("empty csv")?.split(',').map(|h| h.trim().trim_start_matches('#').trim().to_string()).collect();
        let col = |n: &str| head.iter().position(|h| h == n).ok_or(format!("{}: no column {n}", path.display()));
        let (cx, cy, ck, cv) = (col("x_m")?, col("y_m")?, col("kappa_radpm")?, col("vx_mps")?);
        let (mut x, mut y, mut k, mut v) = (vec![], vec![], vec![], vec![]);
        for l in lines {
            let f: Vec<f64> = l.split(',').map(|s| s.trim().parse().unwrap_or(f64::NAN)).collect();
            x.push(f[cx]);
            y.push(f[cy]);
            k.push(f[ck]);
            v.push(f[cv]);
        }
        if x.len() < 3 {
            return Err(format!("{}: {} points", path.display(), x.len()));
        }
        Ok(Self::new(x, y, k, v, true))
    }

    pub fn new(x: Vec<f64>, y: Vec<f64>, kappa: Vec<f64>, v: Vec<f64>, closed: bool) -> Self {
        let n = x.len();
        let mut d: Vec<(f64, f64)> = (0..n).map(|i| (x[(i + 1) % n] - x[i], y[(i + 1) % n] - y[i])).collect();
        if !closed && n >= 2 {
            d[n - 1] = d[n - 2];
        }
        let mut seg: Vec<f64> = d.iter().map(|p| p.0.hypot(p.1)).collect();
        let psi: Vec<f64> = d.iter().map(|p| p.1.atan2(p.0)).collect();
        if !closed {
            seg[n - 1] = 0.0;
        }
        let mut s = vec![0.0; n];
        for i in 1..n {
            s[i] = s[i - 1] + seg[i - 1];
        }
        let length = s[n - 1] + seg[n - 1];
        Self { x, y, kappa, v, psi, seg, s, length, closed }
    }

    pub fn n(&self) -> usize {
        self.x.len()
    }

    /// Nearest segment: local search around `hint` (-10 .. +40 segments), global without one.
    pub fn project(&self, x: f64, y: f64, hint: Option<usize>) -> Projection {
        let n = self.n();
        let window = 40i64;
        let idx: Vec<usize> = match hint {
            None => (0..n).collect(),
            Some(h) if self.closed => (-window / 4..window).map(|k| (h as i64 + k).rem_euclid(n as i64) as usize).collect(),
            Some(h) => ((h as i64 - window / 4).max(0) as usize..(h + window as usize).min(n)).collect(),
        };
        let idx: Vec<usize> = if self.closed { idx } else { idx.into_iter().filter(|&i| i + 1 < n).collect() };
        let mut best: Option<(f64, usize, f64, f64, f64)> = None; // d2, i, t, qx, qy
        for &i in &idx {
            let j = (i + 1) % n;
            let (px, py) = (self.x[i], self.y[i]);
            let (dx, dy) = (self.x[j] - px, self.y[j] - py);
            let l2 = (dx * dx + dy * dy).max(1e-9);
            let t = (((x - px) * dx + (y - py) * dy) / l2).clamp(0.0, 1.0);
            let (qx, qy) = (px + t * dx, py + t * dy);
            let d2 = (x - qx).powi(2) + (y - qy).powi(2);
            if best.is_none_or(|b| d2 < b.0) {
                best = Some((d2, i, t, qx, qy));
            }
        }
        let (_, i, t, qx, qy) = best.unwrap_or((0.0, 0, 0.0, self.x[0], self.y[0]));
        let psi = self.psi[i];
        let e = -psi.sin() * (x - qx) + psi.cos() * (y - qy);
        let mut s = self.s[i] + t * self.seg[i];
        if self.closed {
            s = s.rem_euclid(self.length);
        }
        Projection { i, t, s, e, psi }
    }

    /// Linear interpolation of a field at arc length s (wraps on a closed line, clamps on an open one).
    pub fn at(&self, s: f64, f: Field) -> f64 {
        let arr = match f {
            Field::X => &self.x,
            Field::Y => &self.y,
            Field::Kappa => &self.kappa,
            Field::V => &self.v,
        };
        let n = self.n();
        let s = if self.closed { s.rem_euclid(self.length) } else { s.clamp(0.0, self.length) };
        let i = (self.s.partition_point(|&v| v <= s).saturating_sub(1)).min(n - 1);
        if !self.closed && i >= n - 1 {
            return arr[n - 1];
        }
        let j = (i + 1) % n;
        let t = (s - self.s[i]) / self.seg[i].max(1e-9);
        arr[i] + t * (arr[j] - arr[i])
    }
}
