//! SE(2) helpers in the mapper's conventions (same as tools/loc_data/locest/mapper.py).

pub type Pose = [f64; 3];
pub type M3 = [[f64; 3]; 3];

pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// X ⊕ z: z in X's frame.
pub fn oplus(x: &Pose, z: &Pose) -> Pose {
    let (s, c) = x[2].sin_cos();
    [x[0] + c * z[0] - s * z[1], x[1] + s * z[0] + c * z[1], wrap(x[2] + z[2])]
}

/// Xj in Xi's frame.
pub fn rel(xi: &Pose, xj: &Pose) -> Pose {
    let (s, c) = xi[2].sin_cos();
    let (dx, dy) = (xj[0] - xi[0], xj[1] - xi[1]);
    [c * dx + s * dy, -s * dx + c * dy, wrap(xj[2] - xi[2])]
}

/// Global perturbation -> frame of a node with heading th.
pub fn brot(th: f64) -> M3 {
    let (s, c) = th.sin_cos();
    [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]
}

pub fn mul(a: &M3, b: &M3) -> M3 {
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    r
}

pub fn tr(a: &M3) -> M3 {
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = a[j][i];
        }
    }
    r
}

pub fn scale(a: &M3, k: f64) -> M3 {
    a.map(|r| r.map(|v| v * k))
}

pub fn add(a: &M3, b: &M3) -> M3 {
    let mut r = *a;
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] += b[i][j];
        }
    }
    r
}

pub fn mv(a: &M3, v: &[f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2])
}

/// Inverse of a 3×3 matrix (None when singular).
pub fn inv(a: &M3) -> Option<M3> {
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-300 || !det.is_finite() {
        return None;
    }
    let mut r = [[0.0; 3]; 3];
    r[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / det;
    r[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / det;
    r[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / det;
    r[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / det;
    r[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / det;
    r[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / det;
    r[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / det;
    r[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / det;
    r[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / det;
    Some(r)
}

/// Symmetric 3×3 eigen decomposition (Jacobi): (eigenvalues, eigenvectors as columns).
pub fn eigh(a: &M3) -> ([f64; 3], M3) {
    let mut a = *a;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off < 1e-15 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs()).max(1e-300) {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let th = 0.5 * (a[q][q] - a[p][p]) / a[p][q];
            let t = th.signum() / (th.abs() + (th * th + 1.0).sqrt());
            let t = if th == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for k in 0..3 {
                let (akp, akq) = (a[k][p], a[k][q]);
                a[k][p] = c * akp - s * akq;
                a[k][q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let (apk, aqk) = (a[p][k], a[q][k]);
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for k in 0..3 {
                let (vkp, vkq) = (v[k][p], v[k][q]);
                v[k][p] = c * vkp - s * vkq;
                v[k][q] = s * vkp + c * vkq;
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

/// L with LᵀL = Ω (Ω symmetrised, eigenvalues floored at 1e-9), as locest.mapper.chol_info.
pub fn chol_info(om: &M3) -> M3 {
    let mut s = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            s[i][j] = 0.5 * (om[i][j] + om[j][i]) + if i == j { 1e-9 } else { 0.0 };
        }
    }
    let (ev, v) = eigh(&s);
    let mut l = [[0.0; 3]; 3];
    for r in 0..3 {
        let sq = ev[r].max(1e-9).sqrt();
        for c in 0..3 {
            l[r][c] = sq * v[c][r];
        }
    }
    l
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chol_info_reproduces_the_information() {
        let om = [[4.0, 1.0, 0.5], [1.0, 3.0, 0.2], [0.5, 0.2, 2.0]];
        let l = chol_info(&om);
        let r = mul(&tr(&l), &l);
        for i in 0..3 {
            for j in 0..3 {
                assert!((r[i][j] - om[i][j]).abs() < 1e-6, "{r:?}");
            }
        }
    }

    #[test]
    fn rel_inverts_oplus() {
        let a = [1.0, -2.0, 0.7];
        let z = [0.3, 0.1, -0.2];
        let b = oplus(&a, &z);
        let r = rel(&a, &b);
        for k in 0..3 {
            assert!((r[k] - z[k]).abs() < 1e-12);
        }
    }
}
