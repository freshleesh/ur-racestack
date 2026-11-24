//! The measurement behind `fix_gp_sanity`: candidate start values and bounds on every fit recorded
//! from the pipeline, scored against the true speed and `d`.
use serde_json::Value;
use std::path::PathBuf;
use unicorn_core::GlobalWaypoints;
use unicorn_prediction::gp::{initial_theta, prediction_in_range, theta_bounds, Gp, Kernel};
use unicorn_prediction::interp::np_interp;

fn fv(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

fn main() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let wp = GlobalWaypoints::load(
        root.join("../unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"),
    )
    .unwrap();
    let s: Vec<f64> = wp.iqp.iter().map(|w| w.s_m).collect();
    let vx: Vec<f64> = wp.iqp.iter().map(|w| w.vx_mps).collect();
    let l = *s.last().unwrap();
    let grid: Vec<f64> = s[..s.len() - 1].to_vec();
    let fits: Value = serde_json::from_slice(
        &std::fs::read(root.join("baseline/fixtures/prediction_real_fits.json")).unwrap(),
    )
    .unwrap();
    let (lo0, hi0) = theta_bounds();
    let tp = std::f64::consts::TAU;
    let names = ["base", "scaled", "scaled+capl", "capl", "scaled+floor"];
    let mut rej = [[0usize; 2]; 2];
    let mut agg = vec![(0.0f64, 0usize, 0usize, 0.0f64, 0usize, 0usize); names.len()];
    for f in fits["fits"].as_array().unwrap() {
        let label = f["label"].as_str().unwrap();
        let (x, y) = (fv(&f["x"]), fv(&f["y"]));
        let matern = f["kernel"] == "matern";
        let kernel = if matern {
            Kernel::Matern32
        } else {
            Kernel::Rbf
        };
        let scen = label.split('/').next().unwrap();
        let scale = match scen {
            "dirty" => 0.9,
            "sparse_fast" => 2.0,
            _ => 0.8,
        };
        // Which of the two is it: `d` fits only on half laps with the Matern kernel.
        let truth: Vec<f64> = if matern {
            grid.iter()
                .map(|&q| 0.12 * (tp * q / l * 3.0).sin() + 0.05 * (tp * q / l * 7.0).sin())
                .collect()
        } else {
            np_interp(&grid, &s, &vx)
                .unwrap()
                .iter()
                .map(|v| scale * v)
                .collect()
        };
        let (xmin, xmax) = x
            .iter()
            .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
        let span = (xmax - xmin).max(1e-3);
        // Only score the part of the lap the data covers.
        let idx: Vec<usize> = (0..grid.len())
            .filter(|&i| {
                let g = grid[i];
                (g >= xmin && g <= xmax) || (g + l >= xmin && g + l <= xmax)
            })
            .collect();
        let q: Vec<f64> = idx
            .iter()
            .map(|&i| {
                if grid[i] >= xmin && grid[i] <= xmax {
                    grid[i]
                } else {
                    grid[i] + l
                }
            })
            .collect();
        let tr: Vec<f64> = idx.iter().map(|&i| truth[i]).collect();
        let m2 = y.iter().map(|v| v * v).sum::<f64>() / y.len() as f64;
        let mean = y.iter().sum::<f64>() / y.len() as f64;
        let var = y.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / y.len() as f64;
        let scaled = [
            m2.max(1e-6).ln().clamp(lo0[0], hi0[0]),
            (span / 20.0).ln().clamp(lo0[1], hi0[1]),
            (0.1 * var).max(1e-6).ln().clamp(lo0[2], hi0[2]),
            0.0,
        ];
        let mut capped = hi0;
        capped[1] = (span / 2.0).ln().clamp(lo0[1], hi0[1]);
        let mut floor = lo0;
        floor[2] = (1e-3 * var).max(1e-6).ln().clamp(lo0[2], hi0[2]);
        let variants: Vec<([f64; 4], [f64; 4], [f64; 4])> = vec![
            (initial_theta(), lo0, hi0),
            (scaled, lo0, hi0),
            (scaled, lo0, capped),
            (initial_theta(), lo0, capped),
            (scaled, floor, capped),
        ];
        let mut line = format!(
            "{label:28} {:6} n={:4}",
            if matern { "d/mat" } else { "vs/rbf" },
            x.len()
        );
        let (ymin, ymax) = y
            .iter()
            .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
        for (vi, (start, lo, hi)) in variants.iter().enumerate() {
            let mut gp = Gp::new(kernel);
            let r = match gp.fit_from(&x, &y, start, lo, hi) {
                Ok(r) => r,
                Err(e) => {
                    line += &format!(" | ERR {e}");
                    continue;
                }
            };
            let (mut m, mut sd) = (Vec::new(), Vec::new());
            gp.predict(&q, &mut m, &mut sd).unwrap();
            let rmse = (m
                .iter()
                .zip(&tr)
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                / m.len().max(1) as f64)
                .sqrt();
            let (pmin, pmax) = m
                .iter()
                .fold((f64::MAX, f64::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
            // Spread under 1e-13 noise on y, 6 runs.
            let mut lmls = vec![r.lml];
            for sd_i in 1..4u32 {
                let yy: Vec<f64> = y
                    .iter()
                    .enumerate()
                    .map(|(i, v)| {
                        v * (1.0
                            + 1e-13
                                * (((i as f64 + 1.0) * 12.9898 * sd_i as f64).sin() * 43758.5453)
                                    .fract())
                    })
                    .collect();
                let mut g2 = Gp::new(kernel);
                if let Ok(r2) = g2.fit_from(&x, &yy, start, lo, hi) {
                    lmls.push(r2.lml);
                }
            }
            let spread = lmls.iter().cloned().fold(f64::MIN, f64::max)
                - lmls.iter().cloned().fold(f64::MAX, f64::min);
            if vi == 1 {
                let in_range = prediction_in_range(&m, &q, &x, &y);
                let good = rmse < 1.0;
                rej[usize::from(in_range)][usize::from(good)] += 1;
                if !in_range {
                    println!("REJECT {label} n={} rmse {rmse:.3} predicted [{pmin:.2},{pmax:.2}] data [{ymin:.2},{ymax:.2}]", x.len());
                } else if !good {
                    println!("KEPT   {label} n={} rmse {rmse:.3} predicted [{pmin:.2},{pmax:.2}] data [{ymin:.2},{ymax:.2}]", x.len());
                }
            }
            let a = &mut agg[vi];
            a.0 += rmse;
            a.1 += 1;
            a.2 += r.nfev;
            a.3 = a.3.max(rmse);
            if spread > 1e-6 {
                a.4 += 1;
            }
            if pmax > ymax + 0.25 * (ymax - ymin) || pmin < ymin - 0.25 * (ymax - ymin) {
                a.5 += 1;
            }
            line += &format!(" | {} rmse {rmse:.3} p[{pmin:.2},{pmax:.2}] l {:.1} lml {:.1} ev {} sp {spread:.0e}", names[vi], r.theta[1].exp(), r.lml, r.nfev);
        }
        println!("{line}  y[{ymin:.2},{ymax:.2}]");
    }
    println!("scaled start, range rule. Good means rmse under 1.0 against the truth: rejected bad {} rejected good {} kept bad {} kept good {}", rej[0][0], rej[0][1], rej[1][0], rej[1][1]);
    for (n, a) in names.iter().zip(&agg) {
        println!("{n:14} mean rmse {:.4} worst rmse {:.3} mean nfev {:.1} unstable {} out-of-range {} of {}", a.0 / a.1 as f64, a.3, a.2 as f64 / a.1 as f64, a.4, a.5, a.1);
    }
}
