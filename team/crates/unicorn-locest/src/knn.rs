//! Uniform-grid k nearest neighbours over 2D points (cKDTree's queries for the lidar odometry's local map).

use std::collections::HashMap;

pub struct Knn {
    cell: f64,
    map: HashMap<(i32, i32), Vec<u32>>,
    pub pts: Vec<(f64, f64)>,
}

impl Knn {
    pub fn new(pts: Vec<(f64, f64)>, cell: f64) -> Self {
        let mut map: HashMap<(i32, i32), Vec<u32>> = HashMap::with_capacity(pts.len());
        for (i, &(x, y)) in pts.iter().enumerate() {
            map.entry(((x / cell).floor() as i32, (y / cell).floor() as i32)).or_default().push(i as u32);
        }
        Self { cell, map, pts }
    }

    /// The k nearest (index, distance), nearest first.
    pub fn knn(&self, x: f64, y: f64, k: usize) -> Vec<(usize, f64)> {
        let (cx, cy) = ((x / self.cell).floor() as i32, (y / self.cell).floor() as i32);
        let mut best: Vec<(usize, f64)> = Vec::with_capacity(k + 8);
        let k = k.min(self.pts.len());
        if k == 0 {
            return best;
        }
        let mut r = 0i32;
        loop {
            for i in -r..=r {
                for j in -r..=r {
                    if i.abs() != r && j.abs() != r {
                        continue; // only the ring at distance r
                    }
                    if let Some(v) = self.map.get(&(cx + i, cy + j)) {
                        for &q in v {
                            let p = self.pts[q as usize];
                            best.push((q as usize, (p.0 - x).hypot(p.1 - y)));
                        }
                    }
                }
            }
            if best.len() >= k {
                best.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
                // everything within r cells of the query cell is in: points closer than r·cell are all seen
                if best[k - 1].1 <= r as f64 * self.cell {
                    best.truncate(k);
                    return best;
                }
            }
            r += 1;
            if r > 2000 {
                best.sort_by(|a, b| a.1.total_cmp(&b.1));
                best.truncate(k);
                return best;
            }
        }
    }

    pub fn nearest(&self, x: f64, y: f64) -> (usize, f64) {
        self.knn(x, y, 1).first().copied().unwrap_or((0, f64::INFINITY))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn knn_matches_brute_force() {
        let pts: Vec<(f64, f64)> = (0..500).map(|i| ((i as f64 * 0.37).sin() * 3.0, (i as f64 * 0.91).cos() * 2.0 + i as f64 * 0.001)).collect();
        let k = super::Knn::new(pts.clone(), 0.1);
        for q in [(0.1, 0.2), (2.9, -1.9), (10.0, 10.0)] {
            let mut bf: Vec<(usize, f64)> = pts.iter().enumerate().map(|(i, p)| (i, (p.0 - q.0).hypot(p.1 - q.1))).collect();
            bf.sort_by(|a, b| a.1.total_cmp(&b.1));
            let got = k.knn(q.0, q.1, 6);
            for (g, b) in got.iter().zip(&bf) {
                assert!((g.1 - b.1).abs() < 1e-12, "{got:?} {:?}", &bf[..6]);
            }
        }
    }
}
