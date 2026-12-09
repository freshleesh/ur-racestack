//! The ff controller core on a bag: ticks at the recorded /ff/debug times, inputs = the latest /car_state/odom,
//! /vesc/odom, /imu/data (z) and /ilc/kappa before each tick (log time), parameters from ff_controller.yaml.
//! Prints how far the replay is from what the car's node published, and writes the inputs and outputs as CSV
//! (for comparing with ff_core.py on the same inputs).
//!
//!     cargo run --release -p unicorn-ff --bin ffreplay -- <bag> <raceline.csv> <ff_controller.yaml> [--set k=v ...]
//!         [--csv out.csv] [--ilc-csv ilc.csv]

use std::path::Path;
use unicorn_ff::{FFController, GainLearner, Params, Raceline};
use unicorn_vehid::bag::{self, Cdr};

/// `key: value` lines of a ROS parameter yaml (numbers, bools, [lists]); comments dropped.
fn yaml_params(text: &str) -> std::collections::HashMap<String, String> {
    text.lines()
        .filter_map(|l| {
            let l = l.split('#').next().unwrap_or("").trim();
            let (k, v) = l.split_once(':')?;
            let v = v.trim();
            (!v.is_empty()).then(|| (k.trim().to_string(), v.to_string()))
        })
        .collect()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 3 {
        eprintln!("usage: ffreplay <bag> <raceline.csv> <ff_controller.yaml> [--set k=v ...] [--csv out.csv] [--ilc-csv ilc.csv]");
        std::process::exit(2);
    }
    let get = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let mut y = yaml_params(&std::fs::read_to_string(&a[2]).unwrap());
    for (i, x) in a.iter().enumerate() {
        if x == "--set" {
            let (k, v) = a[i + 1].split_once('=').unwrap();
            y.insert(k.into(), v.into());
        }
    }
    let f = |k: &str, d: f64| y.get(k).and_then(|v| v.parse().ok()).unwrap_or(d);
    let b = |k: &str, d: bool| y.get(k).map_or(d, |v| v == "true" || v == "True");
    let list = |k: &str| -> Vec<f64> { y.get(k).map_or(vec![], |v| v.trim_matches(|c| c == '[' || c == ']').split(',').filter_map(|x| x.trim().parse().ok()).collect()) };
    let line = Raceline::from_csv(Path::new(&a[1])).unwrap();
    let sr = f("slip_right", -1.0);
    let p = Params {
        l: f("wheelbase", 0.33),
        tau: f("tau", 0.08),
        zeta: f("zeta", 0.9),
        l_min: f("l_min", 1.0),
        steer_max_left: f("steer_max_left", 0.31),
        steer_max_right: f("steer_max_right", 0.31),
        steer_rate: f("steer_rate", 8.0),
        speed_scale: f("speed_scale", 0.3),
        v_max: f("v_max", 2.0),
        v_min_cmd: f("v_min_cmd", 0.5),
        accel: f("accel", 1.5),
        decel: f("decel", 3.0),
        speed_preview: f("speed_preview", 0.25),
        v_gain_floor: 0.5,
        ff_preview: Some(f("ff_preview", 0.2)),
        slip_per_ay: f("slip_per_ay", 0.0),
        slip_right: (sr >= 0.0).then_some(sr),
        slip_offset: f("slip_offset", 0.0),
        slip_ff: f("slip_ff", 0.0),
        g_right: f("g_right", 1.0),
    };
    let mut c = FFController::new(line, p.clone(), f("g0", 1.0));
    c.set_g_table(&list("g_table_v"), &list("g_table_g"));
    let mut lr = GainLearner::new(c.g, f("learn_delay", p.tau), p.l, f("g_min", 0.6), f("g_max", 1.8));
    lr.right = p.g_right;
    let (learn_g, ay_max, use_ilc, rate) = (b("learn_g", true), f("learn_ay_max", 3.5), b("ilc", true), f("rate", 50.0));

    // the bag, in log-time order
    #[derive(Clone)]
    enum Ev {
        Pose(f64, f64, f64),
        Wheel(f64),
        Yaw(f64),
        Ilc(Vec<f64>),
        Tick(Vec<f64>),
    }
    let mut evs: Vec<(f64, Ev)> = vec![];
    bag::for_each(Path::new(&a[0]), &["/car_state/odom", "/vesc/odom", "/imu/data", "/ilc/kappa", "/ff/debug"], |tp, t, m| {
        let Some(mut cd) = Cdr::new(m) else { return };
        match tp {
            "/car_state/odom" | "/vesc/odom" => {
                cd.header();
                cd.string();
                let Some(q) = cd.f64s(7) else { return };
                cd.f64s(36);
                let Some(tw) = cd.f64s(1) else { return };
                if tp == "/vesc/odom" {
                    evs.push((t, Ev::Wheel(tw[0])));
                } else {
                    let yaw = (2.0 * (q[6] * q[5] + q[3] * q[4])).atan2(1.0 - 2.0 * (q[4] * q[4] + q[5] * q[5]));
                    evs.push((t, Ev::Pose(q[0], q[1], yaw)));
                }
            }
            "/imu/data" => {
                cd.header();
                cd.f64s(13);
                if let Some(w) = cd.f64s(3) {
                    evs.push((t, Ev::Yaw(w[2])));
                }
            }
            _ => {
                cd.layout();
                let n = cd.u32().unwrap_or(0) as usize;
                if let Some(v) = cd.f64s(n) {
                    evs.push((t, if tp == "/ilc/kappa" { Ev::Ilc(v) } else { Ev::Tick(v) }));
                }
            }
        }
    })
    .unwrap();
    evs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let (mut pose, mut v, mut wz, mut ilc): (Option<(f64, f64, f64)>, f64, f64, Option<(f64, Vec<f64>)>) = (None, 0.0, 0.0, None);
    let mut t_last: Option<f64> = None;
    let mut csv = String::from("t,dt,x,y,yaw,v,yaw_rate,ilc_ver,delta,v_cmd,e,e_psi,kappa_ff,kappa_cmd,g_eff,s,rec_delta,rec_e,rec_kappa_ff,rec_g\n");
    let mut ilc_csv = String::new();
    let (mut ilc_ver, mut n, mut dd2, mut dd_max, mut de_max, mut dk_max, mut dg_max) = (0usize, 0usize, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let t0 = evs.first().map_or(0.0, |e| e.0);
    for (t, ev) in evs {
        match ev {
            Ev::Pose(x, yy, yaw) => pose = Some((x, yy, yaw)),
            Ev::Wheel(x) => v = x,
            Ev::Yaw(x) => wz = x,
            Ev::Ilc(d) => {
                if d.len() > 9 && d[0] > 0.0 {
                    ilc_ver += 1;
                    ilc_csv.push_str(&format!("{ilc_ver},{}\n", d.iter().map(|x| format!("{x:.17e}")).collect::<Vec<_>>().join(",")));
                    ilc = Some((d[0], d[1..].to_vec()));
                }
            }
            Ev::Tick(rec) => {
                let Some((x, yy, yaw)) = pose else { continue };
                if rec.len() > 10 && rec[10] < 0.5 {
                    continue; // the node followed a local plan then
                }
                let dt = t_last.map_or(1.0 / rate, |tl| (t - tl).clamp(1e-3, 0.1));
                t_last = Some(t);
                c.ilc = if use_ilc { ilc.clone() } else { None };
                let o = c.step(x, yy, yaw, v, dt);
                lr.push_cmd(t, o.delta);
                if learn_g {
                    let near = (v * wz).abs() > ay_max;
                    let tbl = c.has_g_table().then(|| {
                        let cc = c.clone();
                        move |s: f64| cc.g_table(s)
                    });
                    c.g = lr.update(t, v, wz, dt, o.saturated || near, tbl.as_ref().map(|f| f as &dyn Fn(f64) -> f64));
                }
                n += 1;
                let d = o.delta - rec[4];
                dd2 += d * d;
                dd_max = dd_max.max(d.abs());
                de_max = de_max.max((o.e - rec[0]).abs());
                dk_max = dk_max.max((o.kappa_ff - rec[2]).abs());
                dg_max = dg_max.max((o.g_eff - rec[6]).abs());
                csv.push_str(&format!(
                    "{:.9},{dt:.9},{x:.17e},{yy:.17e},{yaw:.17e},{v:.17e},{wz:.17e},{},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12}\n",
                    t - t0,
                    if c.ilc.is_some() { ilc_ver } else { 0 },
                    o.delta,
                    o.v_cmd,
                    o.e,
                    o.e_psi,
                    o.kappa_ff,
                    o.kappa_cmd,
                    o.g_eff,
                    o.s,
                    rec[4],
                    rec[0],
                    rec[2],
                    rec[6]
                ));
            }
        }
    }
    println!(
        "{n} ticks: replay vs the car's node: delta rms {:.4} max {:.4} rad | e max {:.3} m | kappa_ff max {:.4} 1/m | g_eff max {:.4}",
        (dd2 / n.max(1) as f64).sqrt(),
        dd_max,
        de_max,
        dk_max,
        dg_max
    );
    if let Some(p) = get("--csv") {
        std::fs::write(p, csv).unwrap();
    }
    if let Some(p) = get("--ilc-csv") {
        std::fs::write(p, ilc_csv).unwrap();
    }
}
