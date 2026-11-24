//! Times the Rust GP update on the data baseline/bench_unicorn_prediction.py uses. Run that first,
//! because it writes `prediction_bench_fit.json`:
//!
//!     CARGO_TARGET_DIR=target/unicorn-prediction cargo build --release -p unicorn-prediction --example gp_bench
//!     taskset -c 7 target/unicorn-prediction/release/examples/gp_bench [repeats]

use serde_json::Value;
use std::path::PathBuf;
use std::time::Instant;
use unicorn_core::msgs::{Obstacle, OppWpnt, OpponentTrajectory};
use unicorn_core::GlobalWaypoints;
use unicorn_prediction::ccma::Ccma;
use unicorn_prediction::gaussian_process_opp_traj::GpOppTrajNode;
use unicorn_prediction::gp::{Gp, Kernel};
use unicorn_prediction::opp_prediction::{OppTrajPredictor, Params, StepOutput};
use unicorn_prediction::ObstacleArray;

fn fv(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap_or(f64::NAN))
        .collect()
}

fn show(label: &str, secs: &[f64], extra: &str) {
    let mut a: Vec<f64> = secs.iter().map(|s| s * 1e3).collect();
    a.sort_by(f64::total_cmp);
    let pct = |p: f64| {
        let r = p * (a.len() - 1) as f64;
        let (lo, hi) = (r.floor() as usize, r.ceil() as usize);
        a[lo] + (a[hi] - a[lo]) * (r - lo as f64)
    };
    let mean = a.iter().sum::<f64>() / a.len() as f64;
    println!(
        "{label:44} n={:4} min {:10.3}  p50 {:10.3}  mean {mean:10.3}  p90 {:10.3}  max {:10.3} ms {extra}",
        a.len(),
        a[0],
        pct(0.5),
        pct(0.9),
        a[a.len() - 1]
    );
}

fn main() {
    let repeats: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(10);
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let fixtures = root.join("baseline/fixtures");
    let read = |n: &str| -> Value {
        serde_json::from_slice(&std::fs::read(fixtures.join(n)).unwrap()).unwrap()
    };
    let wp = GlobalWaypoints::load(
        root.join("../unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"),
    )
    .unwrap();

    let data = read("prediction_bench.json");
    let updates = data["updates"].as_object().unwrap();
    // serde_json's map is sorted by key, so restore the recorded order.
    let mut keys: Vec<(usize, &String)> = updates
        .keys()
        .filter(|k| k.starts_with("nominal/"))
        .map(|k| (k[8..].parse().unwrap(), k))
        .collect();
    keys.sort();
    let lists: Vec<_> = keys
        .iter()
        .map(|(_, k)| {
            let u = &updates[k.as_str()];
            (
                u["whole_lap"].as_bool().unwrap(),
                fv(&u["ego"]),
                fv(&u["s"]),
                fv(&u["d"]),
                fv(&u["vs"]),
                fv(&u["vd"]),
                u["around"].as_bool().unwrap(),
            )
        })
        .collect();
    let mut node = GpOppTrajNode::new(&wp.iqp).unwrap();
    let (mut all, mut half, mut whole) = (Vec::new(), Vec::new(), Vec::new());
    for _ in 0..repeats {
        for (w, ego, s, d, vs, vd, around) in &lists {
            let t0 = Instant::now();
            node.update_from_lists(*w, ego, s, d, vs, vd, *around)
                .unwrap();
            let dt = t0.elapsed().as_secs_f64();
            all.push(dt);
            if *w {
                whole.push(dt);
            } else {
                half.push(dt);
            }
        }
    }
    show("update, every nominal update", &all, "");
    show("update, half lap (vs and d GPs)", &half, "");
    show("update, whole lap (vs GP + CCMA)", &whole, "");

    let fit = read("prediction_bench_fit.json");
    let (x, y, q) = (fv(&fit["x"]), fv(&fit["y"]), fv(&fit["q"]));
    println!(
        "fit data: {}: n_train={} n_pred={}",
        fit["key"],
        x.len(),
        q.len()
    );
    let (mut m, mut s) = (Vec::new(), Vec::new());
    for (name, kernel) in [("rbf", Kernel::Rbf), ("matern", Kernel::Matern32)] {
        let mut gp = Gp::new(kernel);
        let (mut fits, mut preds, mut evals) = (Vec::new(), Vec::new(), Vec::new());
        let mut report = None;
        for _ in 0..repeats {
            let t0 = Instant::now();
            report = Some(gp.fit(&x, &y).unwrap());
            let t1 = Instant::now();
            gp.predict(&q, &mut m, &mut s).unwrap();
            std::hint::black_box((&m, &s));
            preds.push(t1.elapsed().as_secs_f64());
            fits.push((t1 - t0).as_secs_f64());
        }
        let r = report.unwrap();
        for _ in 0..repeats.max(20) {
            let t0 = Instant::now();
            std::hint::black_box(gp.log_marginal_likelihood(&r.theta));
            evals.push(t0.elapsed().as_secs_f64());
        }
        show(
            &format!("fit {name}"),
            &fits,
            &format!("lml={:.6} nfev={}", r.lml, r.nfev),
        );
        show(&format!("predict {name} with std"), &preds, "");
        show(&format!("one lml+gradient {name}"), &evals, "");
    }

    for n in [50usize, 100, 200, 400, 800] {
        let sample = |v: &[f64]| -> Vec<f64> {
            (0..n)
                .map(|i| {
                    let idx = i as f64 * (v.len() - 1) as f64 / (n - 1) as f64;
                    let lo = (idx.floor() as usize).min(v.len() - 2);
                    v[lo] + (v[lo + 1] - v[lo]) * (idx - lo as f64)
                })
                .collect()
        };
        let (xs, ys) = (sample(&x), sample(&y));
        let mut gp = Gp::new(Kernel::Rbf);
        let mut a = Vec::new();
        let mut lml = 0.0;
        for _ in 0..(repeats / 3).max(3) {
            let t0 = Instant::now();
            lml = gp.fit(&xs, &ys).unwrap().lml;
            a.push(t0.elapsed().as_secs_f64());
        }
        show(&format!("fit rbf n={n}"), &a, &format!("lml={lml:.6}"));
    }

    let opp = read("prediction_opp.json");
    let tr = &opp["traj"];
    let (ts, td, tx, ty, tv, tvd) = (
        fv(&tr["s"]),
        fv(&tr["d"]),
        fv(&tr["x"]),
        fv(&tr["y"]),
        fv(&tr["vs"]),
        fv(&tr["vd"]),
    );
    let traj = OpponentTrajectory {
        lap_count: tr["lap_count"].as_f64().unwrap(),
        opp_is_on_trajectory: true,
        oppwpnts: (0..ts.len())
            .map(|i| OppWpnt {
                s_m: ts[i],
                d_m: td[i],
                x_m: tx[i],
                y_m: ty[i],
                proj_vs_mps: tv[i],
                vd_mps: tvd[i],
                ..OppWpnt::default()
            })
            .collect(),
    };
    let mut pred = OppTrajPredictor::new(Params::default());
    pred.on_wpnts_updated(&wp.iqp);
    pred.on_center_wpnts(&wp.centerline);
    pred.on_opponent_trajectory(&traj);
    let mut out = StepOutput::default();
    for (label, off) in [
        ("opp_prediction tick, on trajectory", 0.0),
        ("opp_prediction tick, off trajectory", 0.5),
    ] {
        let o = Obstacle {
            id: 4,
            size: 0.3,
            vs: 4.0,
            s_center: ts[100],
            d_center: td[100] + off,
            ..Obstacle::default()
        };
        pred.on_obstacles(&ObstacleArray {
            stamp: 0.0,
            obstacles: vec![o],
        });
        pred.on_odom_frenet(ts[100] - 2.0);
        let mut a = Vec::new();
        for _ in 0..(5 * repeats).max(50) {
            let t0 = Instant::now();
            pred.step(&mut out);
            std::hint::black_box(&out);
            a.push(t0.elapsed().as_secs_f64());
        }
        let mean_us = a.iter().sum::<f64>() / a.len() as f64 * 1e6;
        let last_s = out.obstacles.last().map_or(f64::NAN, |o| o.s_center);
        show(
            label,
            &a,
            &format!(
                "mean {mean_us:.2} us, {} obstacles, force {:?}, last s {last_s:.3}",
                out.obstacles.len(),
                out.force_trailing
            ),
        );
    }

    // The same path the Python bench filters.
    let ccma = Ccma::new(5, 3);
    let pts: Vec<[f64; 2]> = fit["ccma_points"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap()])
        .collect();
    let mut a = Vec::new();
    for _ in 0..repeats.max(20) {
        let t0 = Instant::now();
        std::hint::black_box(ccma.filter(&pts).unwrap());
        a.push(t0.elapsed().as_secs_f64());
    }
    show(&format!("CCMA filter, {} points", pts.len()), &a, "");
}
