//! Each test compares one ported function with the original on `baseline/fixtures/globalplan_units.json`,
//! which `baseline/gen_globalplan_units.py` writes by calling the original Python.

use serde_json::Value;
use std::path::PathBuf;
use std::sync::OnceLock;
use unicorn_globalplan::contours::find_contours_ccomp;
use unicorn_globalplan::fitpack::splprep_periodic;
use unicorn_globalplan::image_ops::{distance_transform_l2_5, morph_open, Gray};
use unicorn_globalplan::nelder_mead::fmin1;
use unicorn_globalplan::np;
use unicorn_globalplan::optimizer::moving_average_closed;
use unicorn_globalplan::planner::{
    compare_direction, conv_psi, extract_centerline, smooth_centerline, PlanError,
};
use unicorn_globalplan::qp::{solve_qp, QpError};
use unicorn_globalplan::savgol::savgol3;
use unicorn_globalplan::skeleton::skeletonize_lee;
use unicorn_globalplan::teaching;
use unicorn_globalplan::tph::{self, TphError};
use unicorn_globalplan::vel_planner::{calc_ax_poss, calc_vel_profile, GgSource, VelInput};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn units() -> &'static Value {
    static U: OnceLock<Value> = OnceLock::new();
    U.get_or_init(|| {
        let p = root().join("baseline/fixtures/globalplan_units.json");
        // json.dump writes NaN and Infinity; none of those fields are read as numbers except through `f`.
        let text = std::fs::read_to_string(p)
            .expect("fixture exists")
            .replace("NaN", "null")
            .replace("-Infinity", "null")
            .replace("Infinity", "null");
        serde_json::from_str(&text).expect("fixture parses")
    })
}

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn vf(v: &Value) -> Vec<f64> {
    v.as_array().expect("array").iter().map(f).collect()
}

fn p2(v: &Value) -> Vec<[f64; 2]> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|r| [f(&r[0]), f(&r[1])])
        .collect()
}

fn c4(v: &Value) -> Vec<[f64; 4]> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|r| [f(&r[0]), f(&r[1]), f(&r[2]), f(&r[3])])
        .collect()
}

fn img(v: &Value) -> Gray {
    Gray {
        h: v["h"].as_u64().unwrap() as usize,
        w: v["w"].as_u64().unwrap() as usize,
        data: v["data"]
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_u64().unwrap() as u8)
            .collect(),
    }
}

#[track_caller]
fn close(a: &[f64], b: &[f64], tol: f64, what: &str) {
    assert_eq!(a.len(), b.len(), "{what}: length");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        let same_nan = x.is_nan() && y.is_nan();
        assert!(
            same_nan || (x - y).abs() <= tol,
            "{what}[{i}]: {x} vs {y} (tol {tol})"
        );
    }
}

#[track_caller]
fn close2(a: &[[f64; 2]], b: &[[f64; 2]], tol: f64, what: &str) {
    assert_eq!(a.len(), b.len(), "{what}: length");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert!(
            (x[0] - y[0]).abs() <= tol && (x[1] - y[1]).abs() <= tol,
            "{what}[{i}]: {x:?} vs {y:?}"
        );
    }
}

#[test]
fn np_interp_matches_including_nonmonotonic_xp() {
    for c in units()["interp"].as_array().unwrap() {
        let out = np::interp(&vf(&c["x"]), &vf(&c["xp"]), &vf(&c["fp"]));
        close(&out, &vf(&c["y"]), 0.0, "interp");
    }
}

#[test]
fn savgol_matches_scipy() {
    for c in units()["savgol"].as_array().unwrap() {
        let out = savgol3(&vf(&c["x"]), c["window"].as_u64().unwrap() as usize).unwrap();
        close(&out, &vf(&c["y"]), 1e-10, "savgol");
    }
    assert!(savgol3(&[1.0; 10], 21).is_none());
    assert!(savgol3(&[1.0; 30], 20).is_none());
}

#[test]
fn morphology_is_exact() {
    for c in units()["morph"].as_array().unwrap() {
        assert_eq!(morph_open(&img(&c["img"]), 9), img(&c["out"]));
    }
}

#[test]
fn distance_transform_is_exact() {
    for c in units()["dist"].as_array().unwrap() {
        let out: Vec<f64> = distance_transform_l2_5(&img(&c["img"]))
            .iter()
            .map(|&v| f64::from(v))
            .collect();
        close(&out, &vf(&c["out"]), 0.0, "distanceTransform");
    }
}

#[test]
fn contours_are_exact_with_order_and_hierarchy() {
    for (n, c) in units()["contours"].as_array().unwrap().iter().enumerate() {
        let out = find_contours_ccomp(&img(&c["img"]));
        let want = c["contours"].as_array().unwrap();
        assert_eq!(out.len(), want.len(), "case {n}: count");
        for (i, (o, w)) in out.iter().zip(want).enumerate() {
            let w: Vec<[i32; 2]> = w
                .as_array()
                .unwrap()
                .iter()
                .map(|p| [p[0].as_i64().unwrap() as i32, p[1].as_i64().unwrap() as i32])
                .collect();
            assert_eq!(o.points, w, "case {n} contour {i}");
            assert_eq!(
                i64::from(o.first_child),
                c["first_child"][i].as_i64().unwrap(),
                "case {n} contour {i} child"
            );
            assert_eq!(
                i64::from(o.parent),
                c["parent"][i].as_i64().unwrap(),
                "case {n} contour {i} parent"
            );
        }
    }
}

#[test]
fn skeleton_is_exact() {
    for (n, c) in units()["skeleton"].as_array().unwrap().iter().enumerate() {
        assert_eq!(skeletonize_lee(&img(&c["img"])), img(&c["out"]), "case {n}");
    }
}

#[test]
fn splprep_matches_fitpack() {
    for c in units()["splprep"].as_array().unwrap() {
        let k = c["k"].as_u64().unwrap() as usize;
        let s = f(&c["s"]);
        let tck = splprep_periodic(&p2(&c["pts"]), k, s).unwrap();
        let what = format!("k={k} s={s}");
        assert_eq!(i64::from(tck.ier), c["ier"].as_i64().unwrap(), "{what} ier");
        close(&tck.t, &vf(&c["t"]), 1e-13, &format!("{what} knots"));
        close(&tck.u, &vf(&c["u"]), 1e-13, &format!("{what} u"));
        assert!(
            (tck.fp - f(&c["fp"])).abs() <= 1e-9 * (1.0 + s),
            "{what} fp {} vs {}",
            tck.fp,
            f(&c["fp"])
        );
        // Evaluated curve, including extrapolation beyond the base interval.
        let ev: Vec<[f64; 2]> = vf(&c["q"]).iter().map(|&q| tck.eval(q)).collect();
        close2(&ev, &p2(&c["eval"]), 1e-7, &format!("{what} eval"));
    }
}

#[test]
fn splprep_rejects_what_fitpack_rejects() {
    let open = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 0.5]];
    assert!(splprep_periodic(&open, 3, 1.0).is_err());
    let repeated = [[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [0.0, 1.0], [0.0, 0.0]];
    assert!(splprep_periodic(&repeated, 3, 1.0).is_err());
    let square = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 0.0]];
    assert!(
        splprep_periodic(&square, 3, 0.0).is_err(),
        "s = 0 is not ported"
    );
}

#[test]
fn fmin_matches_scipy() {
    for c in units()["fmin"].as_array().unwrap() {
        let (a, b) = (f(&c["a"]), f(&c["b"]));
        let func =
            |t: f64| ((t - a).powi(2) + b * b).sqrt() + 0.2 * (9.0 * t).sin().abs() * (t - a).abs();
        let x = fmin1(func, f(&c["x0"]));
        assert!(
            (x - f(&c["x"])).abs() <= 1e-12,
            "x0={} got {x} want {}",
            f(&c["x0"]),
            f(&c["x"])
        );
    }
}

#[test]
fn qp_matches_quadprog() {
    let mut worst = 0.0f64;
    for (i, c) in units()["qp"].as_array().unwrap().iter().enumerate() {
        let r = solve_qp(
            &vf(&c["G"]),
            &vf(&c["a"]),
            &vf(&c["C"]),
            &vf(&c["b"]),
            c["meq"].as_u64().unwrap() as usize,
        )
        .unwrap();
        let want = vf(&c["x"]);
        close(&r.x, &want, 1e-9, &format!("qp {i} x"));
        close(
            &r.x_unconstrained,
            &vf(&c["xu"]),
            1e-9,
            &format!("qp {i} xu"),
        );
        close(
            &r.lagrangian,
            &vf(&c["lagr"]),
            1e-8,
            &format!("qp {i} lagr"),
        );
        assert!((r.obj - f(&c["obj"])).abs() < 1e-9, "qp {i} obj");
        let iters = vf(&c["iters"]);
        assert_eq!(r.iterations[0] as f64, iters[0], "qp {i} added");
        assert_eq!(r.iterations[1] as f64, iters[1], "qp {i} dropped");
        let active: Vec<f64> = r.active.iter().map(|&a| a as f64).collect();
        assert_eq!(active, vf(&c["iact"]), "qp {i} active set");
        for (a, b) in r.x.iter().zip(&want) {
            worst = worst.max((a - b).abs());
        }
    }
    println!("worst |x - x_quadprog| over random QPs: {worst:.2e}");
}

#[test]
fn qp_reports_the_same_failures() {
    let u = units();
    let c = &u["qp_infeasible"];
    assert_eq!(
        solve_qp(&vf(&c["G"]), &vf(&c["a"]), &vf(&c["C"]), &vf(&c["b"]), 0).unwrap_err(),
        QpError::Infeasible
    );
    let c = &u["qp_notpd"];
    assert_eq!(
        solve_qp(&vf(&c["G"]), &vf(&c["a"]), &vf(&c["C"]), &vf(&c["b"]), 0).unwrap_err(),
        QpError::NotPositiveDefinite
    );
    assert_eq!(
        solve_qp(&[1.0], &[1.0, 2.0], &[], &[], 0).unwrap_err(),
        QpError::Dimensions
    );
}

#[test]
fn opt_min_curv_algebra_holds_in_tph() {
    // H = E'E and f = 2E'k are what opt_min_curv relies on instead of TPH's dense products.
    for c in units()["algebra_check"].as_array().unwrap() {
        assert!(f(&c["h_rel"]) < 1e-12, "H differs from E'E: {}", c["h_rel"]);
        assert!(
            f(&c["f_rel"]) < 1e-12,
            "f differs from 2E'k: {}",
            c["f_rel"]
        );
    }
}

#[test]
fn tph_splines_match() {
    let u = units();
    for c in u["calc_splines"].as_array().unwrap() {
        let s =
            tph::calc_splines(&p2(&c["path"]), c["use_dist_scaling"].as_bool().unwrap()).unwrap();
        for (got, want) in [(&s.coeffs_x, c4(&c["cx"])), (&s.coeffs_y, c4(&c["cy"]))] {
            for (a, b) in got.iter().zip(&want) {
                close(a, b, 1e-11, "coeffs");
            }
        }
        close2(&s.normvec, &p2(&c["normvec"]), 1e-11, "normvec");
    }
    let open = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    assert!(matches!(
        tph::calc_splines(&open, true),
        Err(TphError::NotClosed)
    ));

    let c = &u["calc_splines"][0];
    let s = tph::calc_splines(&p2(&c["path"]), true).unwrap();
    let lens = tph::calc_spline_lengths(&s.coeffs_x, &s.coeffs_y);
    close(&lens, &vf(&u["spline_lengths"]), 1e-11, "spline lengths");
    let it = tph::interp_splines(&s.coeffs_x, &s.coeffs_y, &lens, 0.17);
    close2(
        &it.path,
        &p2(&u["interp_splines"]["path"]),
        1e-11,
        "interp path",
    );
    close(
        &it.t_values,
        &vf(&u["interp_splines"]["t"]),
        1e-10,
        "interp t",
    );
    close(
        &it.dists,
        &vf(&u["interp_splines"]["dists"]),
        1e-11,
        "interp dists",
    );
    let inds: Vec<f64> = it.spline_inds.iter().map(|&i| i as f64).collect();
    close(&inds, &vf(&u["interp_splines"]["inds"]), 0.0, "interp inds");
    let (psi, kappa) =
        tph::calc_head_curv_an(&s.coeffs_x, &s.coeffs_y, &it.spline_inds, &it.t_values);
    close(&psi, &vf(&u["head_curv_an"]["psi"]), 1e-11, "psi");
    close(&kappa, &vf(&u["head_curv_an"]["kappa"]), 1e-9, "kappa");
}

#[test]
fn head_curv_num_and_normalize_match() {
    let u = units();
    let c = &u["head_curv_num"];
    let path = p2(&c["path"]);
    let (psi, kappa) = tph::calc_head_curv_num_open(&path, &vec![0.1; path.len() - 1]);
    close(&psi, &vf(&c["psi"]), 1e-14, "psi");
    close(&kappa, &vf(&c["kappa"]), 1e-12, "kappa");
    let c = &u["normalize_psi"];
    let out: Vec<f64> = vf(&c["in"])
        .iter()
        .map(|&v| tph::normalize_psi(v))
        .collect();
    close(&out, &vf(&c["out"]), 1e-15, "normalize_psi");
}

fn track_and_splines() -> (Vec<[f64; 4]>, tph::Splines) {
    let track = c4(&units()["track"]);
    let mut cl: Vec<[f64; 2]> = track.iter().map(|p| [p[0], p[1]]).collect();
    cl.push(cl[0]);
    let spl = tph::calc_splines(&cl, true).unwrap();
    (track, spl)
}

#[test]
fn create_raceline_and_widths_match() {
    let u = units();
    let (track, spl) = track_and_splines();
    let refline: Vec<[f64; 2]> = track.iter().map(|p| [p[0], p[1]]).collect();
    let c = &u["create_raceline"];
    let rl = tph::create_raceline(&refline, &spl.normvec, &vf(&c["alpha"]), 0.2).unwrap();
    close2(&rl.interp.path, &p2(&c["path"]), 1e-11, "raceline");
    close(&rl.interp.t_values, &vf(&c["t"]), 1e-10, "t");
    close(&rl.interp.dists, &vf(&c["dists"]), 1e-11, "dists");
    close(&rl.spline_lengths, &vf(&c["lengths"]), 1e-11, "lengths");
    close(&rl.el_lengths, &vf(&c["el"]), 1e-11, "el");
    let w: Vec<[f64; 2]> = track.iter().map(|p| [p[2], p[3]]).collect();
    let ws = tph::interp_track_widths(&w, &rl.interp.spline_inds, &rl.interp.t_values);
    close2(&ws, &p2(&u["track_widths"]), 1e-10, "widths");
}

#[test]
fn opt_min_curv_matches_including_failure() {
    let (track, spl) = track_and_splines();
    for c in units()["opt_min_curv"].as_array().unwrap() {
        let (bound, w) = (f(&c["bound"]), f(&c["w"]));
        let r = tph::opt_min_curv(&track, &spl.normvec, &spl.system, bound, w);
        if c["failed"].is_null() {
            let r = r.unwrap();
            close(&r.alpha, &vf(&c["alpha"]), 1e-6, "alpha");
            assert!((r.curv_error_max - f(&c["err"])).abs() < 1e-6, "curv error");
        } else {
            let msg = c["failed"].as_str().unwrap();
            let e = r.unwrap_err();
            match e {
                TphError::TrackTooNarrow => {
                    assert!(msg.contains("track might be too small"), "{msg}")
                }
                TphError::Qp(QpError::Infeasible) => assert!(msg.contains("inconsistent"), "{msg}"),
                other => panic!("unexpected error {other} for {msg}"),
            }
        }
    }
}

#[test]
fn opt_shortest_path_matches() {
    let (track, spl) = track_and_splines();
    for c in units()["opt_shortest_path"].as_array().unwrap() {
        let a = tph::opt_shortest_path(&track, &spl.normvec, f(&c["w"])).unwrap();
        close(&a, &vf(&c["alpha"]), 1e-9, "shortest path alpha");
    }
}

#[test]
fn iqp_handler_matches() {
    let u = units();
    let (track, spl) = track_and_splines();
    let r = tph::iqp_handler(&track, &spl.normvec, &spl.system, 1.5, 0.6, 0.3, 4, 0.01).unwrap();
    let c = &u["iqp"];
    close(&r.alpha, &vf(&c["alpha"]), 1e-6, "alpha");
    close2(&r.normvec, &p2(&c["normvec"]), 1e-6, "normvec");
    for (a, b) in r.reftrack.iter().zip(&c4(&c["reftrack"])) {
        close(a, b, 1e-6, "reftrack");
    }
}

#[test]
fn spline_approximation_matches() {
    let (track, _) = track_and_splines();
    for c in units()["spline_approximation"].as_array().unwrap() {
        let out =
            tph::spline_approximation(&track, 3, f(&c["s"]), f(&c["prep"]), f(&c["reg"])).unwrap();
        let want = c4(&c["out"]);
        assert_eq!(out.len(), want.len());
        for (a, b) in out.iter().zip(&want) {
            close(a, b, 1e-8, "spline_approximation");
        }
    }
}

#[test]
fn velocity_planner_matches() {
    let u = units();
    let common = &u["vel_common"];
    let (axm, bax) = (p2(&common["axm"]), p2(&common["bax"]));
    let (kappa, el) = (vf(&common["kappa"]), vf(&common["el"]));
    let ggv: Vec<[f64; 3]> = u["ggv"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| [f(&r[0]), f(&r[1]), f(&r[2])])
        .collect();
    for (i, c) in u["vel"].as_array().unwrap().iter().enumerate() {
        let closed = c["closed"].as_bool().unwrap();
        let loc = (!c["loc_gg"].is_null()).then(|| p2(&c["loc_gg"]));
        let gg = loc.as_deref().map_or(GgSource::Ggv(&ggv), GgSource::LocGg);
        let mu = (!c["mu"].is_null()).then(|| vf(&c["mu"]));
        let els = if closed { &el[..] } else { &el[..el.len() - 1] };
        let vx = calc_vel_profile(&VelInput {
            gg,
            ax_max_machines: &axm,
            b_ax_max_machines: &bax,
            kappa: &kappa,
            el_lengths: els,
            closed,
            drag_coeff: f(&common["drag"]),
            m_veh: f(&common["mass"]),
            v_max: c["v_max"].as_f64(),
            dyn_model_exp: f(&c["dyn_model_exp"]),
            mu: mu.as_deref(),
            v_start: c["v_start"].as_f64(),
            v_end: c["v_end"].as_f64(),
            filt_window: c["filt_window"].as_u64().map(|v| v as usize),
        })
        .unwrap();
        close(&vx, &vf(&c["vx"]), 1e-12, &format!("vel case {i}"));
    }
    for c in u["ax_poss"].as_array().unwrap() {
        let radius = c["radius"].as_f64().unwrap_or(f64::INFINITY);
        let out = calc_ax_poss(
            f(&c["v"]),
            radius,
            &ggv,
            f(&c["mu"]),
            f(&c["exp"]),
            f(&common["drag"]),
            f(&common["mass"]),
            &bax,
            &axm,
            c["mode"] == "decel_backw",
        );
        assert!((out - f(&c["out"])).abs() < 1e-14, "ax_poss {c}");
    }
}

#[test]
fn velocity_planner_rejects_what_the_original_rejects() {
    let ggv = [[0.0, 5.0, 4.5], [10.0, 5.0, 4.5]];
    let m = [[0.0, 5.0], [10.0, 5.0]];
    let base = VelInput {
        gg: GgSource::Ggv(&ggv),
        ax_max_machines: &m,
        b_ax_max_machines: &m,
        kappa: &[0.1, 0.1, 0.1],
        el_lengths: &[0.1, 0.1, 0.1],
        closed: true,
        drag_coeff: 0.01,
        m_veh: 3.0,
        v_max: Some(15.0),
        dyn_model_exp: 1.0,
        mu: None,
        v_start: None,
        v_end: None,
        filt_window: None,
    };
    assert!(calc_vel_profile(&base).is_err(), "ggv does not cover v_max");
    let short = VelInput {
        v_max: Some(5.0),
        el_lengths: &[0.1, 0.1],
        ..base
    };
    assert!(
        calc_vel_profile(&short).is_err(),
        "closed needs equal lengths"
    );
    let even = VelInput {
        v_max: Some(5.0),
        filt_window: Some(4),
        ..base
    };
    assert!(calc_vel_profile(&even).is_err(), "even filter window");
    let open = VelInput {
        v_max: Some(5.0),
        closed: false,
        el_lengths: &[0.1, 0.1],
        ..base
    };
    assert!(calc_vel_profile(&open).is_err(), "unclosed needs v_start");
}

#[test]
fn ax_and_t_profiles_match() {
    let c = &units()["ax_t"];
    let (vx, el) = (vf(&c["vx"]), vf(&c["el"]));
    let mut cl = vx.clone();
    cl.push(vx[0]);
    let ax = tph::calc_ax_profile(&cl, &el);
    close(&ax, &vf(&c["ax"]), 1e-14, "ax");
    let t = tph::calc_t_profile(&vx, &ax, &el).unwrap();
    close(&t, &vf(&c["t"]), 1e-14, "t");
}

#[test]
fn node_methods_match() {
    let u = units();
    let c = &u["extract_centerline"];
    let sk = img(&c["skeleton"]);
    for case in c["cases"].as_array().unwrap() {
        let out = extract_centerline(
            &sk,
            f(&case["cent_length"]),
            0.05,
            case["test_on_car"].as_bool().unwrap(),
            case["editor"].as_bool().unwrap(),
        );
        if case["error"].is_null() {
            let got: Vec<[f64; 2]> = out
                .unwrap()
                .iter()
                .map(|p| [f64::from(p[0]), f64::from(p[1])])
                .collect();
            close2(&got, &p2(&case["out"]), 0.0, "centerline");
        } else {
            assert!(matches!(out.unwrap_err(), PlanError::InvalidContourLengths));
        }
    }
    let line = img(&u["no_closed"]);
    assert!(matches!(
        extract_centerline(&line, 0.0, 0.05, true, true).unwrap_err(),
        PlanError::NoClosedContours
    ));
    for c in u["smooth"].as_array().unwrap() {
        close2(
            &smooth_centerline(&p2(&c["c"])).unwrap(),
            &p2(&c["out"]),
            1e-9,
            "smooth",
        );
    }
    assert!(matches!(
        smooth_centerline(&[[0.0, 0.0]; 30]).unwrap_err(),
        PlanError::CenterlineTooShort(30)
    ));
    let c = &u["conv_psi"];
    let out: Vec<f64> = vf(&c["in"]).iter().map(|&v| conv_psi(v)).collect();
    close(&out, &vf(&c["out"]), 0.0, "conv_psi");
    for c in u["compare_direction"].as_array().unwrap() {
        assert_eq!(
            compare_direction(f(&c[0]), f(&c[1])),
            c[2].as_bool().unwrap()
        );
    }
}

#[test]
fn moving_average_is_the_shortest_path_smoother() {
    let a = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
    let out = moving_average_closed(&a, 3);
    assert_eq!(out.len(), a.len());
    assert!((out[0] - (6.0 + 7.0 + 8.0 + 1.0 + 2.0 + 3.0 + 4.0) / 7.0).abs() < 1e-14);
}

#[test]
fn teaching_helpers_match() {
    let u = units();
    let c = &u["teaching"];
    let (x, y, wr, wl) = (vf(&c["x"]), vf(&c["y"]), vf(&c["w_r"]), vf(&c["w_l"]));
    let (a, b, d, e) = teaching::resample_uniform(&x, &y, &wr, &wl, 0.25);
    for (got, i) in [(&a, 0), (&b, 1), (&d, 2), (&e, 3)] {
        close(got, &vf(&c["resample"][i]), 1e-11, "resample");
    }
    let (psi, kappa) = teaching::geom(&x, &y);
    close(&psi, &vf(&c["psi"]), 1e-14, "psi");
    close(&kappa, &vf(&c["kappa"]), 1e-10, "kappa");
    close(
        &teaching::speed_profile(&x, &y, &kappa, 6.0, 6.0, 4.0),
        &vf(&c["speed"]),
        1e-10,
        "speed",
    );
    let pts: Vec<[f64; 2]> = x.iter().zip(&y).map(|(a, b)| [*a, *b]).collect();
    close(
        &teaching::min_distances(&pts, &p2(&c["boundary"])),
        &vf(&c["min_dist"]),
        1e-13,
        "min_dist",
    );
    assert_eq!(
        c["optimize_implemented"], false,
        "_optimize is a student exercise that raises NotImplementedError"
    );
}

#[test]
fn teaching_extractor_matches() {
    let u = units();
    let c = &u["teaching_extract"];
    let map = root().join("../unicorn-racing-stack/stack_master/maps/f/f.png");
    let img = Gray::read_flipped(&map).unwrap();
    let origin = [f(&c["origin"][0]), f(&c["origin"][1])];
    let out = teaching::extract(&img, f(&c["resolution"]), origin, 0.65, false).unwrap();
    close2(&out.centerline_smooth, &p2(&c["smooth"]), 1e-9, "smooth");
    close2(&out.centerline_meter, &p2(&c["meter"]), 1e-10, "meter");
    // `astype(int)` on a smoothed coordinate that is an integer to within rounding can land on either side
    // (scipy's lstsq and this port differ by about 1e-10 cells). On the axis-aligned straights of this map that
    // moves the lookup one cell at many points. Fed the original's coordinates, the lookup is exact.
    let want = vf(&c["widths"]);
    let dist = distance_transform_l2_5(&out.opening);
    let exact = teaching::track_widths(
        &p2(&c["smooth"]),
        &dist,
        out.opening.h,
        out.opening.w,
        f(&c["resolution"]),
    );
    close(&exact, &want, 0.0, "widths from the original's coordinates");
    let diffs: Vec<f64> = out
        .widths
        .iter()
        .zip(&want)
        .map(|(a, b)| (a - b).abs())
        .collect();
    let moved = diffs.iter().filter(|d| **d != 0.0).count();
    let worst = diffs.iter().cloned().fold(0.0, f64::max);
    println!(
        "teaching widths: {moved} of {} differ, worst {worst:.4} m",
        want.len()
    );
    assert!(
        worst <= 0.03 && moved * 5 <= want.len(),
        "{moved} differ, worst {worst}"
    );
    let (r, l) = out.bounds.unwrap();
    close2(&r, &p2(&c["bound_r"]), 1e-12, "bound right");
    close2(&l, &p2(&c["bound_l"]), 1e-12, "bound left");
    for c in u["teaching_short_smooth"].as_array().unwrap() {
        close2(
            &teaching::smooth_centerline(&p2(&c["c"])),
            &p2(&c["out"]),
            1e-9,
            "short smooth",
        );
    }
}

#[test]
fn np_helpers() {
    assert_eq!(np::linspace(0.0, 1.0, 1), vec![0.0]);
    assert_eq!(np::linspace(0.0, 1.0, 3), vec![0.0, 0.5, 1.0]);
    assert_eq!(np::gradient(&[1.0, 2.0, 4.0]), vec![1.0, 1.5, 2.0]);
    assert_eq!(np::py_round4_str(20.37004348), "20.37");
    assert_eq!(np::py_round4_str(8.0), "8.0");
    assert_eq!(np::py_round4_str(17.91589), "17.9159");
    assert!(np::amax(&[1.0, f64::NAN]).is_nan());
}

#[test]
fn distance_transform_long_range_matches_installed_cv2() {
    let mut a = Gray {
        h: 81,
        w: 81,
        data: vec![255; 81 * 81],
    };
    a.data[40 * 81 + 40] = 0;
    let d = distance_transform_l2_5(&a);
    // cv2.distanceTransform on this image, values printed by Python.
    assert_eq!(d[40 * 81 + 80], 40.0);
    assert!(
        (d[80 * 81 + 80] - 56.00002).abs() < 2e-5,
        "{}",
        d[80 * 81 + 80]
    );
    assert!(
        (d[60 * 81 + 80] - 43.937992).abs() < 2e-5,
        "{}",
        d[60 * 81 + 80]
    );
}
