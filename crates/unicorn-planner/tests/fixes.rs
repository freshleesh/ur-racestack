//! Each `fix_*` flag, with the failing input from the report, off and on. Run with `--nocapture`
//! for the numbers the report quotes.

use std::path::PathBuf;
use unicorn_core::msgs::Obstacle;
use unicorn_core::{FrenetConverter, GlobalWaypoints, Wpnt};
use unicorn_planner::dynamic_avoidance::DynamicParams;
use unicorn_planner::recovery::RecoveryParams;
use unicorn_planner::spliner::SplinerParams;
use unicorn_planner::update_waypoints::UpdateWaypointsParams;
use unicorn_planner::{
    DynamicAvoidance, ObstacleSpliner, OccupancyGrid, RecoverySpliner, UpdateWaypoints,
};

const SCALE: f64 = 0.8;

fn map_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../unicorn-racing-stack/stack_master/maps/f")
}

fn raceline() -> Vec<Wpnt> {
    GlobalWaypoints::load(map_dir().join("global_waypoints.json"))
        .unwrap()
        .iqp
}

fn scaled() -> Vec<Wpnt> {
    raceline()
        .into_iter()
        .map(|w| Wpnt {
            vx_mps: w.vx_mps * SCALE,
            ..w
        })
        .collect()
}

fn converter() -> FrenetConverter {
    let gb = raceline();
    let x: Vec<f64> = gb.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = gb.iter().map(|w| w.y_m).collect();
    FrenetConverter::new(&x, &y, None).unwrap()
}

fn occupancy() -> OccupancyGrid {
    let img = image::open(map_dir().join("f.png")).unwrap().into_luma8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    let mut data = vec![0i8; w * h];
    for y in 0..h {
        for x in 0..w {
            let occ = (255.0 - f64::from(img.get_pixel(x as u32, (h - 1 - y) as u32).0[0])) / 255.0;
            data[y * w + x] = if occ > 0.65 {
                100
            } else if occ < 0.196 {
                0
            } else {
                -1
            };
        }
    }
    OccupancyGrid {
        width: w,
        height: h,
        resolution: 0.05,
        origin_x: -5.0,
        origin_y: -8.35,
        data,
    }
}

fn obstacle(max_s: f64, s: f64, d: f64, length: f64, vs: f64) -> Obstacle {
    let m = |v: f64| unicorn_core::math::py_mod(v, max_s);
    Obstacle {
        id: 1,
        s_start: m(s - length / 2.0),
        s_end: m(s + length / 2.0),
        s_center: m(s),
        d_center: d,
        d_left: d + 0.2,
        d_right: d - 0.2,
        size: 0.4,
        vs,
        is_static: vs == 0.0,
        is_visible: true,
        ..Obstacle::default()
    }
}

// ---------------------------------------------------------------- fix_waypoint_sync

fn updater(fix: bool) -> UpdateWaypoints {
    let params = UpdateWaypointsParams {
        fix_waypoint_sync: fix,
        ..UpdateWaypointsParams::default()
    };
    let mut n = UpdateWaypoints::new(&params);
    n.on_global_waypoints(&raceline());
    n.on_global_waypoints_scaled(scaled());
    n.on_state_machine("GB_TRACK", 0.0);
    n
}

#[test]
fn waypoint_sync_keeps_the_seam_equal() {
    let max_s = raceline().last().unwrap().s_m;
    for (s, speed) in [(max_s, 5.0), (0.01, 4.0)] {
        let mut off = updater(false);
        off.on_odom_frenet(s, speed, 3.0);
        let w = off.step().unwrap();
        let (first, last) = (w[0].vx_mps, w[w.len() - 1].vx_mps);
        println!("[sync] flag off, s={s}: first {first}, last {last}");
        assert!(
            (first - last).abs() > 0.1,
            "the two ends of the closed line disagree"
        );

        let mut on = updater(true);
        on.on_odom_frenet(s, speed, 3.0);
        let w = on.step().unwrap();
        assert_eq!(w[0].vx_mps, speed);
        assert_eq!(w[w.len() - 1].vx_mps, speed);
    }
    // Only the seam changes.
    let (mut off, mut on) = (updater(false), updater(true));
    off.on_odom_frenet(20.0, 3.3, 3.0);
    on.on_odom_frenet(20.0, 3.3, 3.0);
    assert_eq!(off.step().unwrap(), on.step().unwrap());
}

// ---------------------------------------------------------------- fix_recovery_smooth

fn recovery_lengths(
    fix: bool,
    smooth_len: f64,
    s: f64,
    d: f64,
    yaw_err: f64,
    map: &OccupancyGrid,
) -> Vec<Wpnt> {
    let conv = converter();
    let params = RecoveryParams {
        smooth_len,
        fix_recovery_smooth: fix,
        ..RecoveryParams::default()
    };
    let mut n = RecoverySpliner::new(&params).unwrap();
    n.on_map(map).unwrap();
    n.on_global_waypoints(&raceline()).unwrap();
    n.on_global_waypoints_scaled(scaled());
    let (x, y) = conv.get_cartesian(s, d);
    let (dx, dy) = conv.derivative(s);
    n.on_odom_frenet(s, d);
    n.on_odom(x, y, dy.atan2(dx) + yaw_err);
    n.step(0.0).unwrap().recovery
}

#[test]
fn recovery_smooth_scales_both_axes_and_changes_nothing_at_the_default() {
    let map = occupancy();
    let (mut changed, mut ignored_off, mut ignored_on, mut total) = (0, 0, 0, 0);
    for i in 0..60 {
        let s = f64::from(i) * 1.29;
        let a = recovery_lengths(false, 1.0, s, 0.2, 0.2, &map);
        let b = recovery_lengths(true, 1.0, s, 0.2, 0.2, &map);
        assert_eq!(a, b, "the flag must change nothing at smooth_len 1.0");
        let (off0, off3) = (
            recovery_lengths(false, 0.0, s, 0.2, 0.0, &map),
            recovery_lengths(false, 3.0, s, 0.2, 0.0, &map),
        );
        let (on0, on3) = (
            recovery_lengths(true, 0.0, s, 0.2, 0.0, &map),
            recovery_lengths(true, 3.0, s, 0.2, 0.0, &map),
        );
        total += 1;
        changed += usize::from(off3 != on3);
        ignored_off += usize::from(off0 == off3);
        ignored_on += usize::from(on0 == on3);
    }
    println!("[smooth] {total} poses: path differs at smooth_len 3 in {changed}; smooth_len 0 and 3 give the same path in {ignored_off} with the flag off, {ignored_on} with it on");
    assert!(changed > 0);
    assert!(
        ignored_on < ignored_off,
        "on: the parameter takes effect at more poses"
    );
}

// ---------------------------------------------------------------- fix_spliner_obs_propagation

fn spliner(params: &SplinerParams) -> ObstacleSpliner {
    let mut n = ObstacleSpliner::new(params, 0.0);
    n.on_global_waypoints(&raceline()).unwrap();
    n.on_global_waypoints_scaled(scaled());
    n
}

#[test]
fn held_obstacle_is_not_advanced_again() {
    let max_s = raceline().last().unwrap().s_m;
    let msg = obstacle(max_s, 26.0, 0.25, 0.4, 3.0);
    let run = |fix: bool| {
        let mut n = spliner(&SplinerParams {
            fix_spliner_obs_propagation: fix,
            ..SplinerParams::default()
        });
        n.on_odom_frenet(20.0, 0.0, 3.0);
        n.on_obstacles(vec![msg.clone()]);
        (0..5)
            .map(|i| {
                n.step(f64::from(i) * 0.05).unwrap();
                n.last_predicted_s().unwrap()
            })
            .collect::<Vec<f64>>()
    };
    let (off, on) = (run(false), run(true));
    println!("[propagation] same message over 5 ticks: off {off:?}, on {on:?}");
    assert!((off[4] - 28.25).abs() < 1e-9, "off drifts 0.45 m per tick");
    assert!(
        on.iter().all(|s| (s - 26.45).abs() < 1e-9),
        "on stays at message + 0.15 s"
    );
}

/// Prediction error against a true obstacle at 3 m/s, for a 20 Hz planner and several tracker rates.
#[test]
fn propagation_error_by_tracker_rate() {
    let max_s = raceline().last().unwrap().s_m;
    let vs = 3.0;
    for hz in [10.0, 20.0, 25.0, 40.0] {
        let mut row = Vec::new();
        for fix in [false, true] {
            let mut n = spliner(&SplinerParams {
                fix_spliner_obs_propagation: fix,
                ..SplinerParams::default()
            });
            n.on_odom_frenet(20.0, 0.0, 3.0);
            let (mut next_msg, mut sum, mut worst, mut count) = (0.0, 0.0_f64, 0.0_f64, 0);
            for k in 0..20 {
                let t = f64::from(k) * 0.05;
                while next_msg <= t + 1e-9 {
                    n.on_obstacles(vec![obstacle(max_s, 24.0 + vs * next_msg, 0.25, 0.4, vs)]);
                    next_msg += 1.0 / hz;
                }
                n.step(t).unwrap();
                let err = n.last_predicted_s().unwrap() - (24.0 + vs * t);
                sum += err.abs();
                worst = worst.max(err.abs());
                count += 1;
            }
            row.push((sum / f64::from(count), worst));
        }
        println!(
            "[propagation] tracker {hz} Hz: |error| mean/max off {:.3}/{:.3} m, on {:.3}/{:.3} m",
            row[0].0, row[0].1, row[1].0, row[1].1
        );
    }
}

// ---------------------------------------------------------------- fix_spliner_pre_apex

#[test]
fn pre_apex_knots_always_increase() {
    let max_s = raceline().last().unwrap().s_m;
    let bad = SplinerParams {
        pre_apex_dist1: 6.0,
        pre_apex_dist2: 7.0,
        ..SplinerParams::default()
    };
    let run = |p: &SplinerParams| {
        let mut n = spliner(p);
        n.on_odom_frenet(35.0, 0.0, 3.0);
        n.on_obstacles(vec![obstacle(max_s, 40.0, -0.25, 0.4, 0.0)]);
        n.step(0.05)
    };
    assert!(run(&bad).is_err(), "off: the report's failing input raises");
    let fixed = SplinerParams {
        fix_spliner_pre_apex: true,
        ..bad
    };
    let path = run(&fixed).expect("on: it plans").wpnts;
    assert!(!path.is_empty(), "on: a real path, not just Ok");
    println!("[pre_apex] flag on plans {} waypoints", path.len());
    println!(
        "[pre_apex] off {:?}, on {:?}",
        bad.tuning().spline_params,
        fixed.tuning().spline_params
    );

    // Defaults keep their values, and every allowed setting gives increasing knots.
    assert_eq!(
        SplinerParams::default().tuning().spline_params,
        SplinerParams {
            fix_spliner_pre_apex: true,
            ..SplinerParams::default()
        }
        .tuning()
        .spline_params
    );
    let (mut off_bad, mut on_bad, mut total) = (0, 0, 0);
    let grid: Vec<f64> = (1..=16).map(|i| f64::from(i) * 0.5).collect();
    for &a in &grid {
        for &b in &grid {
            for &c in &grid {
                let p = SplinerParams {
                    pre_apex_dist0: a,
                    pre_apex_dist1: b,
                    pre_apex_dist2: c,
                    ..SplinerParams::default()
                };
                let inc = |k: [f64; 7]| k.windows(2).all(|w| w[1] > w[0]);
                total += 1;
                off_bad += usize::from(!inc(p.tuning().spline_params));
                on_bad += usize::from(!inc(SplinerParams {
                    fix_spliner_pre_apex: true,
                    ..p
                }
                .tuning()
                .spline_params));
            }
        }
    }
    println!("[pre_apex] non-increasing knots over {total} settings in the parameter range: off {off_bad}, on {on_bad}");
    assert!(off_bad > 0);
    assert_eq!(on_bad, 0);
}

// ---------------------------------------------------------------- dynamic flags

struct DynOut {
    path: Option<Vec<Wpnt>>,
    side: String,
    merger: Option<[f64; 2]>,
}

fn dynamic(
    params: &DynamicParams,
    s: f64,
    d0: f64,
    ob: &Obstacle,
    map: &OccupancyGrid,
) -> Result<DynOut, String> {
    let conv = converter();
    let mut n = DynamicAvoidance::new(params).unwrap();
    n.on_map(map).unwrap();
    n.on_global_waypoints(&raceline()).unwrap();
    n.on_global_waypoints_scaled(scaled()).unwrap();
    n.on_updated_waypoints(&scaled()).unwrap();
    n.on_behavior();
    n.on_ot_section_check(true);
    let (x, y) = conv.get_cartesian(s, d0);
    let (dx, dy) = conv.derivative(s);
    n.on_odom_frenet(s, d0, 3.0);
    n.on_odom(x, y, dy.atan2(dx));
    n.on_obstacles(vec![ob.clone()]);
    let out = n.step(0.05).map_err(|e| e.to_string())?;
    Ok(DynOut {
        path: out.evasion.map(|o| o.wpnts),
        side: n.last_ot_side().to_string(),
        merger: out.merger,
    })
}

/// Largest gap between a waypoint's `s_m, d_m` and the Frenet position of its own `x, y`.
fn sd_xy_mismatch(path: &[Wpnt], conv: &FrenetConverter, max_s: f64) -> (f64, f64) {
    let (mut es, mut ed) = (0.0_f64, 0.0_f64);
    for w in path {
        let (s, d) = conv.get_frenet(w.x_m, w.y_m);
        let raw = (w.s_m - s).abs();
        es = es.max(raw.min((max_s - raw).abs()));
        ed = ed.max((w.d_m - d).abs());
    }
    (es, ed)
}

/// Signed distance from `from` to `to` along the lap, in `[-L/2, L/2)`.
fn along(from: f64, to: f64, max_s: f64) -> f64 {
    unicorn_core::math::py_mod(to - from + max_s / 2.0, max_s) - max_s / 2.0
}

#[test]
fn dynamic_wrap_over_the_finish_line() {
    let (conv, map) = (converter(), occupancy());
    let max_s = raceline().last().unwrap().s_m;
    let params = [
        DynamicParams::default(),
        DynamicParams {
            fix_dynamic_wrap: true,
            ..DynamicParams::default()
        },
    ];
    let mut paths = [0, 0];
    let mut mismatch = [(0.0_f64, 0.0_f64); 2];
    // Paths whose real end, from its x and y, has passed the obstacle and is back on the raceline.
    let mut rejoined = [0, 0];
    let mut short_of_obstacle = [0, 0];
    let (mut gained, mut lost, mut total) = (0, 0, 0);
    for o_s in [74.0, 75.5, 76.5, 77.3, 0.2, 1.0, 2.5, 4.0] {
        for o_d in [-0.6, -0.2, 0.2, 0.6] {
            for gap in [1.5, 4.0, 6.0] {
                let s = unicorn_core::math::py_mod(o_s - gap, max_s);
                let ob = obstacle(max_s, o_s, o_d, 0.4, 2.0);
                total += 1;
                let mut got = [false; 2];
                for i in 0..2 {
                    let Some(w) = dynamic(&params[i], s, 0.0, &ob, &map).unwrap().path else {
                        continue;
                    };
                    paths[i] += 1;
                    got[i] = true;
                    let (a, b) = sd_xy_mismatch(&w, &conv, max_s);
                    mismatch[i].0 = mismatch[i].0.max(a);
                    mismatch[i].1 = mismatch[i].1.max(b);
                    let end = w[w.len() - 1];
                    let (end_s, end_d) = conv.get_frenet(end.x_m, end.y_m);
                    let past = along(ob.s_end, end_s, max_s);
                    short_of_obstacle[i] += usize::from(past < 0.0);
                    rejoined[i] += usize::from(past > 0.0 && end_d.abs() < 0.1);
                }
                gained += usize::from(!got[0] && got[1]);
                lost += usize::from(got[0] && !got[1]);
            }
        }
    }
    println!(
        "[wrap] {total} inputs around s=0: paths off {} on {} (gained {gained}, lost {lost}); end short of the obstacle off {} on {}; end past it and back on the line off {} on {}; max |s_m - s(x,y)| off {:.2} on {:.2} m; max |d_m - d(x,y)| off {:.3} on {:.3} m",
        paths[0], paths[1], short_of_obstacle[0], short_of_obstacle[1], rejoined[0], rejoined[1],
        mismatch[0].0, mismatch[1].0, mismatch[0].1, mismatch[1].1
    );
    assert!(mismatch[0].0 > 1.0, "off shows the recorded mismatch");
    assert!(mismatch[1].0 < 0.05, "on keeps s paired with x, y");
    assert!(
        short_of_obstacle[0] > 0,
        "off: extrapolated targets end before the obstacle"
    );
    assert_eq!(short_of_obstacle[1], 0);

    // A concrete input voided by extrapolation, and the merger's end point.
    let ob = obstacle(max_s, 76.5, 0.2, 0.4, 2.0);
    assert!(dynamic(&params[0], 72.5, 0.0, &ob, &map)
        .unwrap()
        .path
        .is_none());
    assert!(dynamic(&params[1], 72.5, 0.0, &ob, &map)
        .unwrap()
        .path
        .is_some());
    let ob = obstacle(max_s, 0.2, 0.2, 0.4, 2.0);
    let s = unicorn_core::math::py_mod(0.2 - 4.0, max_s);
    let off = dynamic(&params[0], s, 0.0, &ob, &map)
        .unwrap()
        .merger
        .unwrap();
    let on = dynamic(&params[1], s, 0.0, &ob, &map)
        .unwrap()
        .merger
        .unwrap();
    println!("[wrap] merger for an obstacle at s=0.2: off {off:?}, on {on:?}");
    assert!(off[1] > 70.0, "off reports the largest s on the lap");
    assert!(on[1] < 10.0, "on reports where the path ends");
}

#[test]
fn dynamic_index_scan() {
    let map = occupancy();
    let max_s = raceline().last().unwrap().s_m;
    let (off_p, on_p) = (
        DynamicParams::default(),
        DynamicParams {
            fix_dynamic_index: true,
            ..DynamicParams::default()
        },
    );
    let (mut same, mut differ, mut off_none, mut on_none, mut side_flip, mut total) =
        (0, 0, 0, 0, 0, 0);
    let mut example = Vec::new();
    for length in [0.4, 1.0, 1.5, 2.5, 4.0] {
        for i in 0..25 {
            let o_s = f64::from(i) * 3.0 + 1.0;
            for o_d in [-0.6, -0.3, 0.3, 0.6] {
                let ob = obstacle(max_s, o_s, o_d, length, 2.0);
                let s = o_s - 4.0;
                if s < 0.0 {
                    continue;
                }
                total += 1;
                let (a, b) = (
                    dynamic(&off_p, s, 0.0, &ob, &map),
                    dynamic(&on_p, s, 0.0, &ob, &map),
                );
                let (Ok(a), Ok(b)) = (a, b) else { continue };
                match (&a.path, &b.path) {
                    (None, None) => same += 1,
                    (Some(x), Some(y)) if x == y => same += 1,
                    (x, y) => {
                        differ += 1;
                        off_none += usize::from(x.is_none());
                        on_none += usize::from(y.is_none());
                        if x.is_some() && y.is_some() && a.side != b.side {
                            side_flip += 1;
                        }
                        if example.len() < 6 {
                            example.push((
                                length,
                                o_s,
                                o_d,
                                x.as_ref().map(Vec::len),
                                a.side.clone(),
                                y.as_ref().map(Vec::len),
                                b.side.clone(),
                            ));
                        }
                    }
                }
            }
        }
    }
    // The report's failing input: no path with the flag off, one with it on.
    let ob = obstacle(max_s, 7.0, -0.3, 1.0, 2.0);
    assert!(dynamic(&off_p, 3.0, 0.0, &ob, &map).unwrap().path.is_none());
    assert!(dynamic(&on_p, 3.0, 0.0, &ob, &map).unwrap().path.is_some());
    // A short obstacle takes the fallback from s_center on both settings.
    for i in 0..25 {
        let o_s = f64::from(i) * 3.0 + 5.0;
        let ob = obstacle(max_s, o_s, 0.3, 0.4, 2.0);
        let (a, b) = (
            dynamic(&off_p, o_s - 4.0, 0.0, &ob, &map).unwrap(),
            dynamic(&on_p, o_s - 4.0, 0.0, &ob, &map).unwrap(),
        );
        assert_eq!(a.path, b.path, "s={o_s}");
    }
    println!("[index] {total} inputs: same {same}, differ {differ} (path only with flag on {off_none}, only with flag off {on_none}, opposite side {side_flip}); examples {example:?}");
    assert!(differ > 0);
}
