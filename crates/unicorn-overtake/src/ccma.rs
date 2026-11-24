//! Curvature Corrected Moving Average, the ForzaETH fork of CCMA (`pip install
//! git+https://github.com/ForzaETH/CCMA.git`), with its defaults: Pascal kernels and
//! `filter(points, mode="padding", cc_mode=True)` on 2D points.

#[derive(Debug, Clone, Copy, PartialEq, thiserror::Error)]
pub enum CcmaError {
    #[error("at least 3 points are necessary for the CCMA filtering, got {0}")]
    TooFewPoints(usize),
}

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n == 0.0 {
        a
    } else {
        [a[0] / n, a[1] / n, a[2] / n]
    }
}

/// Row `2 * w` of Pascal's triangle, normalized to sum to one.
fn pascal_weights(w: usize) -> Vec<f64> {
    let row = 2 * w;
    let mut values = vec![1.0f64; row + 1];
    for i in 1..row {
        values[i] = values[i - 1] * (row + 1 - i) as f64 / i as f64;
    }
    let total: f64 = values.iter().sum();
    values.iter().map(|v| v / total).collect()
}

#[derive(Debug, Clone)]
pub struct Ccma {
    w_ma: usize,
    w_cc: usize,
    weights_ma: Vec<f64>,
    weights_cc: Vec<f64>,
    padded: Vec<V3>,
    ma: Vec<V3>,
    curv_vec: Vec<V3>,
    curv: Vec<f64>,
    radii: Vec<f64>,
}

impl Ccma {
    pub fn new(w_ma: usize, w_cc: usize) -> Self {
        Self {
            w_ma,
            w_cc,
            weights_ma: pascal_weights(w_ma),
            weights_cc: pascal_weights(w_cc),
            padded: Vec::new(),
            ma: Vec::new(),
            curv_vec: Vec::new(),
            curv: Vec::new(),
            radii: Vec::new(),
        }
    }

    /// Same length as `points`. Reuses internal buffers between calls.
    pub fn filter(&mut self, points: &[[f64; 2]]) -> Result<Vec<[f64; 2]>, CcmaError> {
        if points.len() < 3 {
            return Err(CcmaError::TooFewPoints(points.len()));
        }
        let (w_ma, w_cc) = (self.w_ma, self.w_cc);
        let w_ccma = w_ma + w_cc + 1;

        let first = [points[0][0], points[0][1], 0.0];
        let last = [
            points[points.len() - 1][0],
            points[points.len() - 1][1],
            0.0,
        ];
        self.padded.clear();
        self.padded.extend(std::iter::repeat_n(first, w_ccma));
        self.padded.extend(points.iter().map(|p| [p[0], p[1], 0.0]));
        self.padded.extend(std::iter::repeat_n(last, w_ccma));

        // np.convolve(mode='valid'). The kernel is symmetric.
        let klen = self.weights_ma.len();
        self.ma.clear();
        for window in self.padded.windows(klen) {
            let mut p = [0.0; 3];
            for (q, w) in window.iter().zip(&self.weights_ma) {
                p[0] += q[0] * w;
                p[1] += q[1] * w;
                p[2] += q[2] * w;
            }
            self.ma.push(p);
        }

        let n_ma = self.ma.len();
        self.curv_vec.clear();
        self.curv_vec.resize(n_ma, [0.0; 3]);
        self.curv.clear();
        self.curv.resize(n_ma, 0.0);
        for i in 1..n_ma.saturating_sub(1) {
            let (p0, p1, p2) = (self.ma[i - 1], self.ma[i], self.ma[i + 1]);
            let v1 = sub(p1, p0);
            let v2 = sub(p2, p1);
            let c = cross(v1, v2);
            let cn = norm(c);
            let curvature = if cn != 0.0 {
                let radius = norm(v1) * norm(v2) * norm(sub(p2, p0)) / (2.0 * cn);
                1.0 / radius
            } else {
                0.0
            };
            let u = unit(c);
            let cv = [curvature * u[0], curvature * u[1], curvature * u[2]];
            self.curv_vec[i] = cv;
            self.curv[i] = norm(cv);
        }

        self.radii.clear();
        self.radii.resize(n_ma, 0.0);
        for idx in 1..n_ma.saturating_sub(1) {
            let alpha = if self.curv[idx] != 0.0 {
                let radius = 1.0 / self.curv[idx];
                let dist = norm(sub(self.ma[idx + 1], self.ma[idx - 1]));
                ((dist / 2.0) / radius).sin()
            } else {
                0.0
            };
            let mut r = self.weights_ma[w_ma];
            for k in 1..=w_ma {
                r += 2.0 * (alpha * k as f64).cos() * self.weights_ma[w_ma + k];
            }
            // Python's max(0.5, r): 0.5 unless r is larger, so a NaN r becomes 0.5.
            self.radii[idx] = if r > 0.5 { r } else { 0.5 };
        }

        let count = self.padded.len() - 2 * w_ccma;
        let mut out = Vec::with_capacity(count);
        for idx in 0..count {
            let tangent = unit(sub(self.ma[w_cc + idx + 2], self.ma[w_cc + idx]));
            let mut shift = [0.0; 3];
            for idx_cc in 0..=2 * w_cc {
                let at = idx + idx_cc + 1;
                if self.curv[at] != 0.0 {
                    let u = unit(self.curv_vec[at]);
                    let weight = self.weights_cc[idx_cc];
                    let magnitude = (1.0 / self.curv[at]) * (1.0 / self.radii[at] - 1.0);
                    shift[0] += u[0] * weight * magnitude;
                    shift[1] += u[1] * weight * magnitude;
                    shift[2] += u[2] * weight * magnitude;
                }
            }
            let c = cross(tangent, shift);
            let base = self.ma[idx + w_cc + 1];
            out.push([base[0] + c[0], base[1] + c[1]]);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pascal_row_is_exact() {
        let w = pascal_weights(1);
        assert_eq!(w, vec![0.25, 0.5, 0.25]);
    }

    #[test]
    fn straight_line_is_preserved() {
        let points: Vec<[f64; 2]> = (0..50).map(|i| [i as f64 * 0.1, 2.0]).collect();
        let out = Ccma::new(10, 3).filter(&points).unwrap();
        assert_eq!(out.len(), 50);
        for (a, b) in out.iter().zip(&points).skip(14).take(20) {
            assert!((a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
        }
    }

    #[test]
    fn too_few_points_is_an_error() {
        assert!(Ccma::new(10, 3).filter(&[[0.0, 0.0]]).is_err());
    }
}
