//! Uniform-grid nearest neighbour over 2D points (the scipy cKDTree queries of the Python tools, bounded radius).

use std::collections::HashMap;

pub struct GridIndex {
    cell: f64,
    map: HashMap<(i64, i64), Vec<u32>>,
    pts: Vec<(f64, f64)>,
}

impl GridIndex {
    pub fn new(pts: &[(f64, f64)], cell: f64) -> Self {
        let mut map: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        for (i, &(x, y)) in pts.iter().enumerate() {
            map.entry(((x / cell).floor() as i64, (y / cell).floor() as i64)).or_default().push(i as u32);
        }
        Self { cell, map, pts: pts.to_vec() }
    }

    /// Nearest point within `r` (r <= cell for a single ring): (index, distance).
    pub fn nearest(&self, x: f64, y: f64, r: f64) -> Option<(usize, f64)> {
        let (cx, cy) = ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64);
        let n = (r / self.cell).ceil() as i64;
        let mut best: Option<(usize, f64)> = None;
        for i in -n..=n {
            for j in -n..=n {
                if let Some(v) = self.map.get(&(cx + i, cy + j)) {
                    for &k in v {
                        let p = self.pts[k as usize];
                        let d = (p.0 - x).hypot(p.1 - y);
                        if d <= r && best.is_none_or(|b| d < b.1) {
                            best = Some((k as usize, d));
                        }
                    }
                }
            }
        }
        best
    }

    /// All pairs (i < j) closer than `r`.
    pub fn pairs(&self, r: f64) -> Vec<(usize, usize)> {
        let n = (r / self.cell).ceil() as i64;
        let mut out = vec![];
        for (&(cx, cy), v) in &self.map {
            for i in -n..=n {
                for j in -n..=n {
                    let Some(w) = self.map.get(&(cx + i, cy + j)) else { continue };
                    for &a in v {
                        for &b in w {
                            if a < b {
                                let (p, q) = (self.pts[a as usize], self.pts[b as usize]);
                                if (p.0 - q.0).hypot(p.1 - q.1) < r {
                                    out.push((a as usize, b as usize));
                                }
                            }
                        }
                    }
                }
            }
        }
        out
    }
}
