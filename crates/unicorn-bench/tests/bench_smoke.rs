//! End-to-end runner checks on the synthetic stadium (no external files needed), plus
//! map f when the stack checkout is present.

use std::path::Path;
use unicorn_bench::report::{html, markdown, summarise, write_csv, write_jsonl};
use unicorn_bench::runner::map_with_boxes;
use unicorn_bench::runner::run_episode_vs;
use unicorn_bench::tracks::RefKind;
use unicorn_bench::{load_stack, run_episode, BenchConfig, Scenario, Track};
use unicorn_zoo::testing::default_track;
use unicorn_zoo::track::profile_lap_time;
use unicorn_zoo::DriverSpec;

fn stadium() -> Track {
    let t = default_track();
    let est = profile_lap_time(&t.refline.wpnts);
    Track {
        name: "stadium".into(),
        source: "synthetic".into(),
        map: t.map.clone(),
        start_line: t.refline.wpnts.clone(),
        refline: t.refline,
        ref_kind: RefKind::CenterlineProfile,
        est_lap_time: est,
        profile: None,
        stack_dir: None,
    }
}

#[test]
fn every_scenario_runs_and_reports() {
    let track = stadium();
    let cfg = BenchConfig::default();
    let mut recs = Vec::new();
    for sc in ["tt", "static", "opp0.5"] {
        let sc = Scenario::parse(sc).unwrap();
        for d in ["stanley", "disparity"] {
            for seed in 0..2 {
                let r =
                    run_episode(&cfg, &DriverSpec::parse(d).unwrap(), d, sc, &track, seed).unwrap();
                assert!(r.completed || r.crash.is_some() || r.timeout);
                assert!(r.compute.p50_us >= 0.0);
                recs.push(r);
            }
        }
    }
    // Stanley completes the time trial; the record carries the sim config.
    let tt: Vec<_> = recs
        .iter()
        .filter(|r| r.scenario == "time_trial" && r.driver_label == "stanley")
        .collect();
    assert!(
        tt.iter().all(|r| r.completed && r.lap_times_s.len() == 1),
        "{:?}",
        tt.iter().map(|r| &r.crash).collect::<Vec<_>>()
    );
    assert_eq!(tt[0].sim_config["num_beams"], 2160);
    // Static obstacles were placed, and the raceline-only tracker hits them.
    let st: Vec<_> = recs
        .iter()
        .filter(|r| r.scenario == "static_obs3")
        .collect();
    assert!(st.iter().all(|r| r.obstacles.len() == 3));
    assert!(st
        .iter()
        .any(|r| r.driver_label == "stanley"
            && r.crash.as_ref().is_some_and(|c| c.kind == "obstacle")));
    // Opponent runs record whether the opponent crashed.
    assert!(recs
        .iter()
        .filter(|r| r.scenario == "opp_k0.5")
        .all(|r| r.opponent_crashed.is_some()));

    let rows = summarise(&recs);
    assert_eq!(rows.len(), 6);
    let dir = std::env::temp_dir().join(format!("unicorn-bench-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    write_jsonl(&dir.join("r.jsonl"), &recs).unwrap();
    write_csv(&dir.join("s.csv"), &rows).unwrap();
    let lines = std::fs::read_to_string(dir.join("r.jsonl")).unwrap();
    assert_eq!(lines.lines().count(), recs.len());
    for l in lines.lines() {
        let v: serde_json::Value = serde_json::from_str(l).unwrap();
        assert!(v["sim_config"]["vehicle"]["mu"].is_number());
    }
    let page = html(&rows, &[], &serde_json::json!({}));
    assert!(page.starts_with("<!doctype html>") && !page.contains("http"));
    assert!(markdown(&rows).contains("| stanley |"));
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn episodes_are_deterministic() {
    let track = stadium();
    let cfg = BenchConfig::default();
    let sc = Scenario::parse("static").unwrap();
    let spec = DriverSpec::parse(r#"mppi:{"samples":128}"#).unwrap();
    let a = run_episode(&cfg, &spec, "m", sc, &track, 5).unwrap();
    let b = run_episode(&cfg, &spec, "m", sc, &track, 5).unwrap();
    assert_eq!(a.progress_m.to_bits(), b.progress_m.to_bits());
    assert_eq!(a.lat_err_rms_m.to_bits(), b.lat_err_rms_m.to_bits());
}

#[test]
fn boxes_are_rendered_as_occupied() {
    let track = stadium();
    let w = track.refline.wpnts[50];
    let m = map_with_boxes(&track.map, &[[w.x_m, w.y_m, w.psi_rad]], 0.5, 0.3).unwrap();
    assert!(track.map.distance_at(w.x_m, w.y_m) > 1.0);
    assert!(m.distance_at(w.x_m, w.y_m) < 0.06);
}

#[test]
fn map_f_time_trial_with_the_stack_controller() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    if !root
        .join("stack_master/maps/f/global_waypoints.json")
        .exists()
    {
        eprintln!("skipping: no stack checkout at {}", root.display());
        return;
    }
    let track = load_stack(&root, "f").unwrap();
    let cfg = BenchConfig::default();
    let r = run_episode(
        &cfg,
        &DriverSpec::parse("map").unwrap(),
        "map",
        Scenario::TimeTrial,
        &track,
        0,
    )
    .unwrap();
    assert!(r.completed, "{:?}", r.crash);
    // The shipped raceline's estimate is 20.37 s; from a standing start MAP runs ~18.5-19.3 s.
    assert!(
        (17.5..21.0).contains(&r.lap_times_s[0]),
        "{:?}",
        r.lap_times_s
    );
}

fn stack_track(name: &str) -> Option<Track> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    if !root
        .join("stack_master/maps")
        .join(name)
        .join("global_waypoints.json")
        .exists()
    {
        eprintln!("skipping: no stack checkout at {}", root.display());
        return None;
    }
    Some(load_stack(&root, name).unwrap())
}

fn stack_spec(extra: &str) -> DriverSpec {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    let mut s = DriverSpec::parse(&format!("unicorn:{{{extra}}}")).unwrap();
    s.params["stack_root"] = serde_json::json!(root);
    s
}

#[test]
fn full_stack_drives_map_f_and_avoids_static_obstacles() {
    let Some(track) = stack_track("f") else {
        return;
    };
    let cfg = BenchConfig::default();
    let tt = run_episode(
        &cfg,
        &stack_spec(""),
        "unicorn",
        Scenario::TimeTrial,
        &track,
        0,
    )
    .unwrap();
    assert!(tt.completed, "{:?} {:?}", tt.crash, tt.driver_errors);
    assert!(tt.driver_errors.is_none(), "{:?}", tt.driver_errors);
    let st = run_episode(
        &cfg,
        &stack_spec(""),
        "unicorn",
        Scenario::parse("static").unwrap(),
        &track,
        0,
    )
    .unwrap();
    assert!(st.completed, "{:?}", st.crash);
    let det = st.detection.expect("the stack has a detector");
    assert_eq!(det.detector, "abd_kf");
    assert!(det.precision.unwrap() > 0.9 && det.tp > 0, "{det:?}");
}

#[test]
fn oracle_detection_is_exact_and_h2h_reports_both_cars() {
    let Some(track) = stack_track("f") else {
        return;
    };
    let mut cfg = BenchConfig::default();
    let spec = DriverSpec::parse(r#"pp:{"detector":"oracle"}"#).unwrap();
    let r = run_episode(
        &cfg,
        &spec,
        "pp",
        Scenario::parse("opp0.5").unwrap(),
        &track,
        1,
    )
    .unwrap();
    let d = r.detection.unwrap();
    assert_eq!(d.precision, Some(1.0));
    assert_eq!(d.recall_near, Some(1.0));
    assert!(
        d.rmse_s_m.unwrap() < 1e-6 && d.rmse_d_m.unwrap() < 1e-6,
        "{d:?}"
    );
    // A raceline tracker rear-ends the slow opponent: contact caused by the ego.
    assert_eq!(r.crash.as_ref().map(|c| c.kind), Some("car"));
    assert_eq!(r.race.as_ref().unwrap().contact, Some("caused"));

    cfg.laps = 1;
    let a = DriverSpec::parse("disparity").unwrap();
    let b = stack_spec("");
    for ahead in [true, false] {
        let sc = Scenario::HeadToHead {
            gap: 4.0,
            ego_ahead: ahead,
        };
        let r =
            run_episode_vs(&cfg, &a, "disparity", sc, &track, 2, Some(("unicorn", &b))).unwrap();
        let rs = r.race.unwrap();
        assert_eq!(rs.ego_started_ahead, ahead);
        assert!(rs.final_position == 1 || rs.final_position == 2);
        assert_eq!(rs.rival, "unicorn");
    }
}
