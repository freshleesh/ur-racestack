//! Keyframe pose graph with two global variables, the wheel scale `sc` and the residual gyro bias `bb` (as
//! tools/loc_data/locest/mapper.py `Graph`): odometry edges use both (`z_xy * sc`, `z_th - bb * dt`), scan and loop
//! edges are pure relative poses. Residuals are whitened with L (LᵀL = the edge's information), soft-L1 loss per
//! residual (scale 3), node 0 fixed (the anchor), priors sc = 1 ± 0.1 and bb = 0 ± 1/`bb_w`. Levenberg–Marquardt on
//! unicorn-slam's 3×3-block sparse Cholesky; the global variables are one extra block (third entry unused).

use crate::math::{chol_info, wrap, Pose, M3};
use unicorn_slam::graph::sparse::BlockMatrix;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Odo,
    Scan,
    Loop,
}

#[derive(Debug, Clone)]
pub struct Edge {
    pub i: usize,
    pub j: usize,
    pub z: Pose,
    pub l: M3,
    pub kind: Kind,
    pub dt: f64,
}

#[derive(Default)]
pub struct Graph {
    pub edges: Vec<Edge>,
}

const F_SCALE: f64 = 3.0;

fn soft_l1(r: f64) -> (f64, f64) {
    // (ρ(r²), ρ'(r²)) of scipy's soft_l1 with f_scale: ρ = 2 f² (sqrt(1 + r²/f²) - 1)
    let z = r * r / (F_SCALE * F_SCALE);
    let s = (1.0 + z).sqrt();
    (2.0 * F_SCALE * F_SCALE * (s - 1.0), 1.0 / s)
}

impl Graph {
    pub fn add(&mut self, i: usize, j: usize, z: Pose, info: &M3, kind: Kind, dt: f64) {
        self.edges.push(Edge { i, j, z, l: chol_info(info), kind, dt });
    }

    pub fn count(&self, kind: Kind) -> usize {
        self.edges.iter().filter(|e| e.kind == kind).count()
    }

    /// Residual (whitened) and its Jacobian [d/dXi (3), d/dXj (3), d/dsc, d/dbb] of one edge.
    fn edge(e: &Edge, xi: &Pose, xj: &Pose, sc: f64, bb: f64) -> ([f64; 3], [[f64; 8]; 3]) {
        let (s, c) = xi[2].sin_cos();
        let (dx, dy) = (xj[0] - xi[0], xj[1] - xi[1]);
        let odo = e.kind == Kind::Odo;
        let k = if odo { sc } else { 1.0 };
        let zt = e.z[2] - if odo { bb * e.dt } else { 0.0 };
        let r0 = [c * dx + s * dy - e.z[0] * k, -s * dx + c * dy - e.z[1] * k, wrap(xj[2] - xi[2] - zt)];
        let mut je = [[0.0; 8]; 3];
        je[0][..6].copy_from_slice(&[-c, -s, -s * dx + c * dy, c, s, 0.0]);
        je[1][..6].copy_from_slice(&[s, -c, -c * dx - s * dy, -s, c, 0.0]);
        je[2][..6].copy_from_slice(&[0.0, 0.0, -1.0, 0.0, 0.0, 1.0]);
        if odo {
            je[0][6] = -e.z[0];
            je[1][6] = -e.z[1];
            je[2][7] = e.dt;
        }
        let mut r = [0.0; 3];
        let mut jr = [[0.0; 8]; 3];
        for a in 0..3 {
            for b in 0..3 {
                r[a] += e.l[a][b] * r0[b];
                for col in 0..8 {
                    jr[a][col] += e.l[a][b] * je[b][col];
                }
            }
        }
        (r, jr)
    }

    fn cost(&self, nodes: &[Pose], sc: f64, bb: f64, bb_w: f64) -> f64 {
        let mut c = 0.0;
        for e in &self.edges {
            let (r, _) = Self::edge(e, &nodes[e.i], &nodes[e.j], sc, bb);
            c += r.iter().map(|&x| soft_l1(x).0).sum::<f64>();
        }
        c += soft_l1(10.0 * (sc - 1.0)).0 + soft_l1(bb_w * bb).0;
        0.5 * c
    }

    /// Optimizes `nodes` (node 0 fixed), `sc` and `bb` in place; returns the final cost (scipy's 0.5 Σ ρ).
    pub fn optimize(&self, nodes: &mut [Pose], sc: &mut f64, bb: &mut f64, bb_w: f64, max_iter: usize) -> f64 {
        let n = nodes.len();
        if n < 2 {
            return 0.0;
        }
        let g_blk = n - 1; // variables: nodes 1..n -> blocks 0..n-1, then the global block
        let var = |k: usize| if k == 0 { None } else { Some(k - 1) };
        let mut cur = self.cost(nodes, *sc, *bb, bb_w);
        let mut lambda = 1e-4;
        for _ in 0..max_iter {
            let mut h = BlockMatrix::new(n);
            let mut g = vec![[0.0f64; 3]; n];
            for e in &self.edges {
                let (r, jr) = Self::edge(e, &nodes[e.i], &nodes[e.j], *sc, *bb);
                // blocks of this edge: (block index, column offset in jr)
                let mut blocks: Vec<(usize, usize)> = vec![];
                if let Some(v) = var(e.i) {
                    blocks.push((v, 0));
                }
                if let Some(v) = var(e.j) {
                    blocks.push((v, 3));
                }
                if e.kind == Kind::Odo {
                    blocks.push((g_blk, 6));
                }
                let col = |a: usize, off: usize, k: usize| -> f64 {
                    if off == 6 && k == 2 {
                        0.0
                    } else {
                        jr[a][off + k]
                    }
                };
                for a in 0..3 {
                    let w = soft_l1(r[a]).1;
                    for (x, &(bp, op)) in blocks.iter().enumerate() {
                        for k in 0..3 {
                            g[bp][k] += w * col(a, op, k) * r[a];
                        }
                        for &(bq, oq) in &blocks[x..] {
                            let mut b = [[0.0; 3]; 3];
                            for p in 0..3 {
                                for q in 0..3 {
                                    b[p][q] = w * col(a, op, p) * col(a, oq, q);
                                }
                            }
                            if bp == bq && op != oq {
                                // the same variable twice (i == j cannot happen; kept for safety)
                                let bt = crate::math::tr(&b);
                                h.add(bp, bq, &crate::math::add(&b, &bt));
                            } else {
                                h.add(bp, bq, &b);
                            }
                        }
                    }
                }
            }
            // priors and the unused third entry of the global block
            let (rs, ws) = (10.0 * (*sc - 1.0), soft_l1(10.0 * (*sc - 1.0)).1);
            let (rb, wb) = (bb_w * *bb, soft_l1(bb_w * *bb).1);
            let mut gp = [[0.0; 3]; 3];
            gp[0][0] = ws * 100.0;
            gp[1][1] = wb * bb_w * bb_w;
            gp[2][2] = 1.0;
            h.add(g_blk, g_blk, &gp);
            g[g_blk][0] += ws * 10.0 * rs;
            g[g_blk][1] += wb * bb_w * rb;
            // LM: (H + λ diag H) δ = -g, accept when the cost drops
            let mut accepted = false;
            for _ in 0..10 {
                let mut hd = h.clone();
                for blk in hd.diag.iter_mut() {
                    for k in 0..3 {
                        blk[k][k] += lambda * blk[k][k].max(1e-9) + 1e-12;
                    }
                }
                let rhs: Vec<[f64; 3]> = g.iter().map(|v| [-v[0], -v[1], -v[2]]).collect();
                let Some(d) = hd.solve(&rhs) else {
                    lambda *= 10.0;
                    continue;
                };
                let mut trial: Vec<Pose> = nodes.to_vec();
                for k in 1..n {
                    let dv = d[k - 1];
                    trial[k] = [trial[k][0] + dv[0], trial[k][1] + dv[1], wrap(trial[k][2] + dv[2])];
                }
                let (tsc, tbb) = (*sc + d[g_blk][0], *bb + d[g_blk][1]);
                let c = self.cost(&trial, tsc, tbb, bb_w);
                if c < cur {
                    let rel = (cur - c) / cur.max(1e-12);
                    nodes.copy_from_slice(&trial);
                    (*sc, *bb) = (tsc, tbb);
                    cur = c;
                    lambda = (lambda / 3.0).max(1e-9);
                    accepted = true;
                    if rel < 1e-9 {
                        return cur;
                    }
                    break;
                }
                lambda *= 4.0;
            }
            if !accepted {
                break;
            }
        }
        cur
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{oplus, rel};

    #[test]
    fn a_loop_corrects_drifting_odometry_and_finds_the_scale() {
        // square of 4 m sides driven twice; odometry 5 % short and turning 0.01 rad too little per corner
        let mut truth = vec![[0.0, 0.0, 0.0]];
        for k in 1..40 {
            let turn = if k % 5 == 0 { std::f64::consts::FRAC_PI_2 } else { 0.0 };
            let step = if k % 5 == 0 { 0.0 } else { 1.0 };
            let p = oplus(truth.last().unwrap(), &[step, 0.0, turn]);
            truth.push(p);
        }
        let mut g = Graph::default();
        let info = [[1e4, 0.0, 0.0], [0.0, 1e4, 0.0], [0.0, 0.0, 1e4]];
        let weak = [[1e2, 0.0, 0.0], [0.0, 1e2, 0.0], [0.0, 0.0, 1e2]];
        let mut nodes = vec![truth[0]];
        for k in 1..truth.len() {
            let z = rel(&truth[k - 1], &truth[k]);
            let zm = [z[0] * 0.95, z[1] * 0.95, z[2] - if z[2] != 0.0 { 0.01 } else { 0.0 }];
            g.add(k - 1, k, zm, &weak, Kind::Odo, 0.0);
            nodes.push(oplus(nodes.last().unwrap(), &zm));
        }
        // scan edges (exact) between consecutive nodes and loop edges to the first lap
        for k in 1..truth.len() {
            g.add(k - 1, k, rel(&truth[k - 1], &truth[k]), &info, Kind::Scan, 0.0);
        }
        for k in 20..truth.len() {
            g.add(k - 20, k, rel(&truth[k - 20], &truth[k]), &info, Kind::Loop, 0.0);
        }
        let (mut sc, mut bb) = (1.0, 0.0);
        g.optimize(&mut nodes, &mut sc, &mut bb, 2000.0, 50);
        let err = nodes.iter().zip(&truth).map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1])).fold(0.0, f64::max);
        assert!(err < 0.01, "max position error {err}");
        assert!((sc - 1.0 / 0.95).abs() < 0.01, "scale {sc}");
    }
}
