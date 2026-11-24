//! odom_calib on a synthetic run along map `f`'s raceline; the repository has no recorded bag.

mod common;
use common::*;
use serde_json::Value;
use unicorn_tools::numpy::*;
use unicorn_tools::odom_calib::calibrate::robust_linfit;
use unicorn_tools::odom_calib::evaluate::{anchor_metrics, umeyama_ape};
use unicorn_tools::odom_calib::online_tuner::*;
use unicorn_tools::odom_calib::pipeline::*;
use unicorn_tools::odom_calib::util::{align_yaw_offset, se2_align};
use unicorn_tools::odom_calib::*;
use unicorn_tools::pitwall::Telemetry;

fn bag(v: &Value) -> BagData {
    let pose = |p: &Value| PoseSeries {
        t: nums(&p["t"]),
        x: nums(&p["x"]),
        y: nums(&p["y"]),
        yaw: nums(&p["yaw"]),
    };
    BagData {
        duration: num(&v["duration"]),
        gt: pose(&v["gt"]),
        vo: pose(&v["vo"]),
        core: CoreSeries {
            t: nums(&v["core"]["t"]),
            erpm: nums(&v["core"]["erpm"]),
        },
        servo: ServoSeries {
            t: nums(&v["servo"]["t"]),
            servo: nums(&v["servo"]["servo"]),
        },
        imu: ImuSeries {
            t: nums(&v["imu"]["t"]),
            yaw: nums(&v["imu"]["yaw"]),
            gyro_z: nums(&v["imu"]["gyro_z"]),
        },
        ack: AckSeries {
            t: nums(&v["ack"]["t"]),
            ack_steer: nums(&v["ack"]["ack_steer"]),
        },
    }
}

fn stride(v: &[f64]) -> Vec<f64> {
    v.iter().step_by(25).copied().collect()
}

/// Relative difference, for quantities of very different sizes.
fn rel(a: f64, b: f64) -> f64 {
    if a == b || (a.is_nan() && b.is_nan()) {
        0.0
    } else {
        (a - b).abs() / b.abs().max(1.0)
    }
}

fn check_run(name: &str, d: &BagData, exp: &Value, find_lag: bool) -> f64 {
    let out = run_pipeline("bag.mcap", d, OLD_DEFAULTS, WHEELBASE, find_lag).unwrap();
    let mut worst = 0.0_f64;
    let mut cmp = |label: &str, a: f64, b: &Value| {
        let e = rel(a, num(b));
        assert!(e < 1e-6, "{name} {label}: {a} vs {b}");
        worst = worst.max(e);
    };
    let s = &exp["speed"];
    for (label, a) in [
        ("gain", out.speed.gain),
        ("offset", out.speed.offset),
        ("gain_dist", out.speed.gain_dist),
        ("gain_ratio", out.speed.gain_ratio),
        ("gain_offsetfit", out.speed.gain_offsetfit),
        ("offset_offsetfit", out.speed.offset_offsetfit),
        ("r2", out.speed.r2),
        ("rms_old", out.speed.rms_old),
        ("rms_new", out.speed.rms_new),
    ] {
        cmp(&format!("speed.{label}"), a, &s[label]);
    }
    assert_eq!(out.speed.n as u64, s["n"].as_u64().unwrap());
    let st = &exp["steer"];
    for (label, a) in [
        ("gain", out.steer.gain),
        ("offset", out.steer.offset),
        ("response_ratio", out.steer.response_ratio),
        ("corr", out.steer.corr),
        ("lag_s", out.steer.lag_s),
        ("gain_gt", out.steer.gain_gt),
        ("rms_old", out.steer.rms_old),
        ("rms_new", out.steer.rms_new),
        ("max_steer_deg", out.steer.max_steer_deg),
    ] {
        cmp(&format!("steer.{label}"), a, &st[label]);
    }
    assert_eq!(out.steer.method, st["method"].as_str().unwrap());
    assert_eq!(i64::from(out.steer.sign), st["sign"].as_i64().unwrap());
    assert_eq!(out.steer.n as u64, st["n"].as_u64().unwrap());
    cmp("dist.gt_len", out.dist.gt_len, &exp["dist"]["gt_len"]);
    cmp(
        "dist.old",
        out.dist.odom_len_old,
        &exp["dist"]["odom_len_old"],
    );
    cmp(
        "dist.new",
        out.dist.odom_len_new,
        &exp["dist"]["odom_len_new"],
    );
    cmp(
        "dist.vo",
        out.dist.vesc_odom_rec_len,
        &exp["dist"]["vesc_odom_rec_len"],
    );
    for (k, v) in exp["dist"]["decim"].as_object().unwrap() {
        cmp(
            &format!("decim {k}"),
            out.dist.decim_lengths[&k.parse::<usize>().unwrap()],
            v,
        );
    }
    let g = &exp["gtm"];
    for (label, a) in [
        ("x", &out.gtm.x),
        ("y", &out.gtm.y),
        ("yaw", &out.gtm.yaw),
        ("v_body", &out.gtm.v_body),
        ("v_lat", &out.gtm.v_lat),
        ("speed", &out.gtm.speed),
        ("yaw_rate", &out.gtm.yaw_rate),
    ] {
        for (x, e) in stride(a).iter().zip(g[label].as_array().unwrap()) {
            cmp(&format!("gtm.{label}"), *x, e);
        }
    }
    for (t, e) in out.trajs.iter().zip(exp["trajs"].as_array().unwrap()) {
        assert_eq!(t.name, e["name"].as_str().unwrap());
        for (label, a) in [("x", &t.x), ("y", &t.y), ("yaw", &t.yaw)] {
            for (x, v) in stride(a).iter().zip(e[label].as_array().unwrap()) {
                cmp(&format!("{}.{label}", t.name), *x, v);
            }
        }
    }
    let ms = exp["metrics"].as_array().unwrap();
    assert_eq!(out.metrics.len(), ms.len());
    for (m, e) in out.metrics.iter().zip(ms) {
        assert_eq!(m.name, e["name"].as_str().unwrap());
        assert_eq!(m.n as u64, e["n"].as_u64().unwrap());
        for (label, a) in [
            ("ape_rmse", m.ape_rmse),
            ("ape_mean", m.ape_mean),
            ("ape_median", m.ape_median),
            ("ape_max", m.ape_max),
            ("final_drift", m.final_drift),
            ("path_len", m.path_len),
            ("drift_pct", m.drift_pct),
            ("yaw_rmse_deg", m.yaw_rmse_deg),
            ("rpe_rmse", m.rpe_rmse),
        ] {
            cmp(&format!("{}.{label}", m.name), a, &e[label]);
        }
    }
    let _ = &mut cmp;
    assert_eq!(
        out.report,
        exp["report"].as_str().unwrap(),
        "{name}: report text"
    );
    let tum: Vec<&str> = out.tum[0].1.lines().take(40).collect();
    let tum_exp: Vec<&str> = exp["tum_head"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert_eq!(tum, tum_exp, "{name}: TUM head");
    worst
}

#[test]
fn full_pipeline_matches_the_original() {
    let f = fixture("odom_calib");
    let d = bag(&f["bag"]);
    let d2 = bag(&f["bag2"]);
    let a = check_run("full", &d, &f["full"], true);
    let b = check_run("nolag", &d, &f["nolag"], false);
    let c = check_run("noack", &d2, &f["noack"], true);
    println!("odom_calib worst relative differences: full {a:e}, nolag {b:e}, noack {c:e}");
}

#[test]
fn numerical_primitives_match_numpy_and_scipy() {
    let f = fixture("odom_calib");
    let p = &f["prim"];
    let mut worst_fit = 0.0_f64;
    for case in p["fits"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let fit = robust_linfit(
            &nums(&case["x"]),
            &nums(&case["y"]),
            case["intercept"].as_bool().unwrap(),
        );
        for (label, a, b) in [
            ("slope", fit.slope, &case["slope"]),
            ("intercept", fit.intercept, &case["icpt"]),
            ("r2", fit.r2, &case["r2"]),
            ("r2_in", fit.r2_in, &case["r2_in"]),
            ("inlier_frac", fit.inlier_frac, &case["inlier_frac"]),
        ] {
            assert_close(a, num(b), 1e-7, &format!("{name}.{label}"));
            worst_fit = worst_fit.max((a - num(b)).abs());
        }
        if name != "exact" {
            max_err(
                &fit.weights,
                &nums(&case["weights"]),
                1e-6,
                &format!("{name}.weights"),
            );
        }
    }
    println!("robust_linfit worst {worst_fit:e}");
    for c in p["savgol"].as_array().unwrap() {
        let out = savgol_filter(
            &nums(&c["x"]),
            c["window"].as_u64().unwrap() as usize,
            c["poly"].as_u64().unwrap() as usize,
            c["deriv"].as_u64().unwrap() as usize,
            num(&c["delta"]),
        )
        .unwrap();
        let e = max_err(&out, &nums(&c["out"]), 1e-8, "savgol");
        println!("savgol w={} d={}: {e:e}", c["window"], c["deriv"]);
    }
    max_err(
        &unwrap(&nums(&p["unwrap"]["x"])),
        &nums(&p["unwrap"]["out"]),
        1e-12,
        "unwrap",
    );
    let v = nums(&p["percentile_x"]);
    for row in p["percentile"].as_array().unwrap() {
        assert_close(
            percentile(&v, num(&row[0])),
            num(&row[1]),
            1e-14,
            "percentile",
        );
    }
    max_err(
        &gradient(&nums(&p["gradient"]["y"]), &nums(&p["gradient"]["x"])),
        &nums(&p["gradient"]["out"]),
        1e-11,
        "gradient",
    );
    assert_close(
        corrcoef(&nums(&p["corrcoef"]["x"]), &nums(&p["corrcoef"]["y"])),
        num(&p["corrcoef"]["out"]),
        1e-13,
        "corrcoef",
    );
    max_err(
        &polyfit(&nums(&p["polyfit"]["x"]), &nums(&p["polyfit"]["y"]), 1),
        &nums(&p["polyfit"]["out"]),
        1e-11,
        "polyfit",
    );
    let (xp, fp) = (nums(&p["interp"]["xp"]), nums(&p["interp"]["fp"]));
    for (q, e) in nums(&p["interp"]["q"])
        .iter()
        .zip(nums(&p["interp"]["out"]))
    {
        assert_close(interp(*q, &xp, &fp), e, 0.0, "interp");
    }
    for row in p["interp"]["descending"].as_array().unwrap() {
        assert_close(
            interp(num(&row[0]), &[2.0, 1.0], &[10.0, 20.0]),
            num(&row[1]),
            0.0,
            "descending interp",
        );
    }
    let pts = |v: &Value| {
        v.as_array()
            .unwrap()
            .iter()
            .map(|r| [num(&r[0]), num(&r[1])])
            .collect::<Vec<_>>()
    };
    let (src, dst) = (pts(&p["se2_src"]), pts(&p["se2_dst"]));
    for (flag, key) in [(false, "se2_False"), (true, "se2_True")] {
        let key = if flag { "se2_True" } else { key };
        let al = se2_align(&src, &dst, flag);
        let e = &p[key];
        assert_close(al.theta, num(&e["theta"]), 1e-10, "se2 theta");
        assert_close(al.t[0], num(&e["t"][0]), 1e-9, "se2 tx");
        assert_close(al.t[1], num(&e["t"][1]), 1e-9, "se2 ty");
        assert_close(al.s, num(&e["s"]), 1e-10, "se2 s");
        for (a, r) in al.aligned.iter().zip(e["aligned_head"].as_array().unwrap()) {
            assert_close(a[0], num(&r[0]), 1e-9, "se2 aligned");
            assert_close(a[1], num(&r[1]), 1e-9, "se2 aligned");
        }
    }
    let d = bag(&f["bag"]);
    let gt_at: Vec<f64> = d
        .imu
        .t
        .iter()
        .map(|t| interp(*t, &d.gt.t, &d.gt.yaw))
        .collect();
    let (o, sign) = align_yaw_offset(&d.imu.yaw, &gt_at);
    assert_close(o, num(&p["align_yaw"][0]), 1e-10, "yaw offset");
    assert_eq!(sign, num(&p["align_yaw"][1]));

    // analyze_ekf.py's anchor and umeyama metrics.
    let gt0 = d.gt.t[0];
    let a = &p["anchor"];
    let gt = PoseSeries {
        t: d.gt.t.iter().map(|t| t - gt0).collect(),
        ..d.gt.clone()
    };
    let est = PoseSeries {
        t: nums(&a["est_t"]),
        x: d.vo.x.clone(),
        y: d.vo.y.clone(),
        yaw: d.vo.yaw.clone(),
    };
    let m = anchor_metrics(&est, &gt).unwrap();
    assert_close(m.drift_rmse, num(&a["drift_rmse"]), 1e-9, "anchor rmse");
    assert_close(m.final_err, num(&a["final"]), 1e-9, "anchor final");
    assert_close(m.max_err, num(&a["max"]), 1e-9, "anchor max");
    assert_close(m.yaw_rmse_deg, num(&a["yaw_rmse"]), 1e-9, "anchor yaw");
    assert_close(
        umeyama_ape(&est, &gt).unwrap(),
        num(&a["umeyama"]),
        1e-9,
        "umeyama",
    );
}

#[derive(Default)]
struct Ordered(Vec<(String, f64, bool)>);

impl Telemetry for Ordered {
    fn log(&mut self, key: &str, value: f64) {
        self.0.push((key.to_string(), value, false));
    }
    fn event(&mut self, name: &str) {
        self.0.push((name.to_string(), 0.0, true));
    }
}

#[test]
fn online_tuner_matches_the_original() {
    let f = fixture("online");
    let mut worst = 0.0_f64;
    for (name, case) in f["cases"].as_object().unwrap() {
        let mut n = OnlineVescTuner::new(OnlineTunerParams::default());
        let recs = case["rec"].as_array().unwrap();
        let mut r = 0;
        for e in case["events"].as_array().unwrap() {
            let t = ((num(&e[1]) * 1e9).round_ties_even() as i64) as f64 * 1e-9;
            match e[0].as_str().unwrap() {
                "odom" => {
                    let yaw = num(&e[5]);
                    let (qz, qw) = ((yaw / 2.0).sin(), (yaw / 2.0).cos());
                    n.on_odom(
                        t,
                        num(&e[2]),
                        num(&e[3]),
                        num(&e[4]),
                        (2.0 * qw * qz).atan2(1.0 - 2.0 * qz * qz),
                    );
                }
                "core" => n.on_core(t, num(&e[2])),
                "servo" => n.on_servo(t, num(&e[2])),
                _ => {
                    let mut tele = Ordered::default();
                    let line = n.on_tick(t, &mut tele);
                    let exp = &recs[r];
                    let list = exp["tele"].as_array().unwrap();
                    assert_eq!(tele.0.len(), list.len(), "{name} tick {r}");
                    for (o, x) in tele.0.iter().zip(list) {
                        if x[0] == "event" {
                            assert_eq!(o.0, x[1].as_str().unwrap(), "{name} tick {r}");
                        } else {
                            assert_eq!(o.0, x[0].as_str().unwrap());
                            let want = num(&x[1]);
                            let err = rel(o.1, want);
                            assert!(err < 1e-6, "{name} tick {r} {}: {} vs {want}", o.0, o.1);
                            worst = worst.max(err);
                        }
                    }
                    assert_eq!(line.is_none(), list.is_empty());
                    let (a, b, c) = n.estimates();
                    for (ours, theirs) in [
                        (a, &exp["est"][0]),
                        (b, &exp["est"][1]),
                        (c, &exp["est"][2]),
                    ] {
                        assert_eq!(ours.is_some(), !theirs.is_null(), "{name} tick {r}");
                    }
                    r += 1;
                }
            }
        }
        assert_eq!(r, recs.len());
    }
    println!("online tuner worst relative difference {worst:e}");
}

#[test]
fn short_or_empty_inputs_are_errors_not_panics() {
    let empty = BagData::default();
    assert!(run_pipeline("x", &empty, OLD_DEFAULTS, WHEELBASE, false).is_err());
    let small = BagData {
        gt: PoseSeries {
            t: vec![0.0, 0.1, 0.2],
            x: vec![0.0, 1.0, 2.0],
            y: vec![0.0; 3],
            yaw: vec![0.0; 3],
        },
        ..BagData::default()
    };
    assert!(run_pipeline("x", &small, OLD_DEFAULTS, WHEELBASE, false).is_err());
    assert!(savgol_filter(&[1.0, 2.0], 5, 2, 0, 1.0).is_none());
}
