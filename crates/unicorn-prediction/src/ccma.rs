//! Curvature Corrected Moving Average, from the ForzaETH fork the stack installs
//! (`git+https://github.com/ForzaETH/CCMA.git`, `src/ccma/ccma.py`). This port covers what
//! `gaussian_process_opp_traj` calls: the Pascal kernel with `filter(points)` in padding mode on 2D
//! points. This fork limits the MA radius at 0.5; upstream UniBwTAS/ccma uses a different value.

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum CcmaError {
    #[error("at least 3 points are necessary for CCMA filtering, got {0}")]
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

fn pascal_weights(w: usize) -> Vec<f64> {
    let mut row = vec![1.0_f64];
    for _ in 0..2 * w {
        let mut next = Vec::with_capacity(row.len() + 1);
        next.push(1.0);
        for pair in row.windows(2) {
            next.push(pair[0] + pair[1]);
        }
        next.push(1.0);
        row = next;
    }
    let sum: f64 = row.iter().sum();
    row.iter().map(|v| v / sum).collect()
}

#[derive(Debug, Clone)]
pub struct Ccma {
    w_ma: usize,
    w_cc: usize,
    w_ccma: usize,
    weights_ma: Vec<f64>,
    weights_cc: Vec<f64>,
}

impl Ccma {
    pub fn new(w_ma: usize, w_cc: usize) -> Self {
        Self {
            w_ma,
            w_cc,
            w_ccma: w_ma + w_cc + 1,
            weights_ma: pascal_weights(w_ma),
            weights_cc: pascal_weights(w_cc),
        }
    }

    /// `CCMA.filter(points)` with `mode="padding"`, `cc_mode=True`. The output has the input's length.
    pub fn filter(&self, points: &[[f64; 2]]) -> Result<Vec<[f64; 2]>, CcmaError> {
        if points.len() < 3 {
            return Err(CcmaError::TooFewPoints(points.len()));
        }
        let pad = self.w_ccma;
        let mut padded: Vec<V3> = Vec::with_capacity(points.len() + 2 * pad);
        let first = [points[0][0], points[0][1], 0.0];
        let last = [
            points[points.len() - 1][0],
            points[points.len() - 1][1],
            0.0,
        ];
        padded.extend(std::iter::repeat_n(first, pad));
        padded.extend(points.iter().map(|p| [p[0], p[1], 0.0]));
        padded.extend(std::iter::repeat_n(last, pad));

        // np.convolve(..., mode='valid')
        let k = self.weights_ma.len();
        let ma: Vec<V3> = padded
            .windows(k)
            .map(|win| {
                let mut p = [0.0; 3];
                for (w, q) in self.weights_ma.iter().rev().zip(win) {
                    p[0] += w * q[0];
                    p[1] += w * q[1];
                    p[2] += w * q[2];
                }
                p
            })
            .collect();

        let m = ma.len();
        let mut curv_vec = vec![[0.0; 3]; m];
        let mut curv = vec![0.0; m];
        let mut alphas = vec![0.0; m];
        let mut radii = vec![0.0; m];
        for i in 1..m - 1 {
            let (v1, v2) = (sub(ma[i], ma[i - 1]), sub(ma[i + 1], ma[i]));
            let c = cross(v1, v2);
            let cn = norm(c);
            let curvature = if cn != 0.0 {
                let radius = norm(v1) * norm(v2) * norm(sub(ma[i + 1], ma[i - 1])) / (2.0 * cn);
                1.0 / radius
            } else {
                0.0
            };
            let u = unit(c);
            curv_vec[i] = [curvature * u[0], curvature * u[1], curvature * u[2]];
            curv[i] = norm(curv_vec[i]);
            if curv[i] != 0.0 {
                let radius = 1.0 / curv[i];
                let dist = norm(sub(ma[i + 1], ma[i - 1]));
                alphas[i] = ((dist / 2.0) / radius).sin();
            }
            let mut r = self.weights_ma[self.w_ma];
            for j in 1..=self.w_ma {
                r += 2.0 * (alphas[i] * j as f64).cos() * self.weights_ma[self.w_ma + j];
            }
            // Python's max(0.5, r).
            radii[i] = if r > 0.5 { r } else { 0.5 };
        }

        let mut out = Vec::with_capacity(points.len());
        for idx in 0..padded.len() - 2 * self.w_ccma {
            let tangent = unit(sub(ma[self.w_cc + idx + 2], ma[self.w_cc + idx]));
            let mut shift = [0.0; 3];
            for cc in 0..2 * self.w_cc + 1 {
                let j = idx + cc + 1;
                if curv[j] != 0.0 {
                    let u = unit(curv_vec[j]);
                    let magnitude = (1.0 / curv[j]) * (1.0 / radii[j] - 1.0);
                    let w = self.weights_cc[cc];
                    shift[0] += u[0] * w * magnitude;
                    shift[1] += u[1] * w * magnitude;
                    shift[2] += u[2] * w * magnitude;
                }
            }
            let c = cross(tangent, shift);
            let base = ma[idx + self.w_cc + 1];
            out.push([base[0] + c[0], base[1] + c[1]]);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_line_stays_on_the_line_and_keeps_length() {
        let pts: Vec<[f64; 2]> = (0..40).map(|i| [i as f64 * 0.1, 0.0]).collect();
        let f = Ccma::new(10, 3).filter(&pts).unwrap();
        assert_eq!(f.len(), pts.len());
        assert!(f.iter().all(|p| p[1].abs() < 1e-12));
    }

    #[test]
    fn too_few_points_is_an_error() {
        assert!(Ccma::new(10, 3).filter(&[[0.0, 0.0], [1.0, 0.0]]).is_err());
    }
}
