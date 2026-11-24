//! Each `fix_*` flag: the failing input misbehaves with the flag off and behaves with it on.

use serde_json::Value;
use std::path::PathBuf;
use unicorn_core::msgs::{Obstacle, OppWpnt, ProjOppPoint, ProjOppTraj};
use unicorn_core::{GlobalWaypoints, Wpnt};
use unicorn_prediction::gaussian_process_opp_traj::{GpOppTrajNode, Params as GpParams};
use unicorn_prediction::gp::{scaled_start, theta_bounds, Gp, Kernel};
use unicorn_prediction::opponent_trajectory::{OpponentTrajectoryNode, Params};
use unicorn_prediction::ObstacleArray;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn wpnts() -> Vec<Wpnt> {
    GlobalWaypoints::load(
        root().join("../unicorn-racing-stack/stack_master/maps/f/global_waypoints.json"),
    )
    .unwrap()
    .iqp
}

fn fv(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

fn vs_range(w: &[OppWpnt]) -> (f64, f64) {
    w.iter().fold((f64::MAX, f64::MIN), |a, p| {
        (a.0.min(p.proj_vs_mps), a.1.max(p.proj_vs_mps))
    })
}

/// The recorded whole-lap updates of a scenario, in order.
fn recorded(prefix: &str) -> Vec<Value> {
    let g: Value = serde_json::from_slice(
        &std::fs::read(root().join("baseline/fixtures/prediction_bench.json")).unwrap(),
    )
    .unwrap();
    let map = g["updates"].as_object().unwrap();
    let mut keys: Vec<(usize, &String)> = map
        .keys()
        .filter(|k| k.starts_with(prefix))
        .map(|k| (k[prefix.len()..].parse().unwrap(), k))
        .collect();
    keys.sort();
    keys.iter().map(|(_, k)| map[k.as_str()].clone()).collect()
}

fn run(
    node: &mut GpOppTrajNode,
    u: &Value,
) -> unicorn_prediction::gaussian_process_opp_traj::UpdateInfo {
    node.update_from_lists(
        u["whole_lap"].as_bool().unwrap(),
        &fv(&u["ego"]),
        &fv(&u["s"]),
        &fv(&u["d"]),
        &fv(&u["vs"]),
        &fv(&u["vd"]),
        u["around"].as_bool().unwrap(),
    )
    .unwrap()
}

#[test]
fn fix_gp_sanity_removes_the_flat_profile_and_rejects_the_peak() {
    let wp = wpnts();
    let updates = recorded("sparse_fast/");
    let sanity = GpParams {
        fix_gp_sanity: true,
        ..GpParams::default()
    };

    // The constant 8.05 m/s profile: `length_scale` on its 1e5 bound.
    let flat = updates.iter().find(|u| {
        u["s"].as_array().unwrap().len() >= 200 && {
            let mut off = GpOppTrajNode::with_params(&wp, GpParams::default()).unwrap();
            run(&mut off, u);
            let r = vs_range(off.oppwpnts());
            r.1 - r.0 < 0.05
        }
    });
    let flat = flat.expect("a recorded update gives a flat profile with the flag off");
    let mut on = GpOppTrajNode::with_params(&wp, sanity).unwrap();
    let info = run(&mut on, flat);
    assert!(
        info.vs.theta[1].exp() < 100.0,
        "length scale {}",
        info.vs.theta[1].exp()
    );
    let r = vs_range(on.oppwpnts());
    assert!(r.1 - r.0 > 5.0, "profile {r:?}");

    // The peak of about 27 m/s for about 15 m/s of data: a fit that leaves the observed range.
    let peak = updates
        .iter()
        .find(|u| {
            let (x, y) = (fv(&u["s"]), fv(&u["vs"]));
            let (lo, hi) = theta_bounds();
            let mut gp = Gp::new(Kernel::Rbf);
            gp.fit_from(&x, &y, &scaled_start(&x, &y), &lo, &hi).is_ok()
                && u["whole_lap"].as_bool().unwrap()
                && {
                    let mut node = GpOppTrajNode::with_params(&wp, sanity).unwrap();
                    run(&mut node, u).vs_rejected
                }
        })
        .expect("a recorded update is rejected");
    let mut node = GpOppTrajNode::with_params(&wp, sanity).unwrap();
    assert!(run(&mut node, peak).vs_rejected);
    // Nothing earlier to keep, so it falls back to the prediction limited to the data's range.
    let top = fv(&peak["vs"]).into_iter().fold(f64::MIN, f64::max);
    assert!(
        vs_range(node.oppwpnts()).1 <= top,
        "{:?}, data top {top}",
        vs_range(node.oppwpnts())
    );
    let mut node = GpOppTrajNode::with_params(&wp, sanity).unwrap();
    let earlier = updates
        .iter()
        .find(|u| !u["whole_lap"].as_bool().unwrap())
        .unwrap();
    run(&mut node, earlier);
    let kept: Vec<f64> = node.oppwpnts().iter().map(|w| w.proj_vs_mps).collect();
    assert!(run(&mut node, peak).vs_rejected);
    let now: Vec<f64> = node.oppwpnts().iter().map(|w| w.proj_vs_mps).collect();
    // Where an earlier fit gave a speed, it is kept.
    for (a, b) in kept.iter().zip(&now) {
        if *a != 100.0 {
            assert_eq!(a, b);
        }
    }
    assert!(
        kept.contains(&100.0),
        "the earlier fit covers part of the lap"
    );
}

#[test]
fn fix_gp_sanity_rejects_no_fit_of_a_normal_run() {
    let wp = wpnts();
    let mut node = GpOppTrajNode::with_params(
        &wp,
        GpParams {
            fix_gp_sanity: true,
            ..GpParams::default()
        },
    )
    .unwrap();
    for u in recorded("nominal/") {
        let info = run(&mut node, &u);
        assert!(!info.vs_rejected && !info.d_rejected);
    }
}

/// A lap with no detections between 30 and 36 m, so that the GP's uncertainty peaks at 33 m.
fn peak_of_vs_var(fix: bool) -> f64 {
    let wp = wpnts();
    let l = wp[wp.len() - 1].s_m;
    let ego: Vec<f64> = wp[..wp.len() - 1].iter().map(|w| w.s_m).collect();
    let s: Vec<f64> = (0..)
        .map(|i| i as f64 * 0.2)
        .take_while(|&v| v < l)
        .filter(|v| !(30.0..36.0).contains(v))
        .collect();
    let vs: Vec<f64> = s.iter().map(|v| 4.0 + (v * 0.2).sin()).collect();
    let zeros = vec![0.0; s.len()];
    let mut node = GpOppTrajNode::with_params(
        &wp,
        GpParams {
            fix_gp_var_align: fix,
            ..GpParams::default()
        },
    )
    .unwrap();
    node.update_from_lists(true, &ego, &s, &zeros, &vs, &zeros, false)
        .unwrap();
    let best = node.oppwpnts().iter().fold((f64::MIN, 0.0), |a, w| {
        if w.vs_var > a.0 {
            (w.vs_var, w.s_m)
        } else {
            a
        }
    });
    best.1
}

#[test]
fn fix_gp_var_align_puts_the_uncertainty_where_the_gap_is() {
    let (off, on) = (peak_of_vs_var(false), peak_of_vs_var(true));
    assert!((off - 33.0).abs() > 2.0, "off: peak at {off}");
    assert!((on - 33.0).abs() < 0.5, "on: peak at {on}");
}

fn half_lap(
    lap: f64,
    s: impl Iterator<Item = f64>,
    l: f64,
    vs: impl Fn(f64) -> f64,
) -> ProjOppTraj {
    let detections: Vec<ProjOppPoint> = s
        .enumerate()
        .map(|(i, v)| ProjOppPoint {
            s: v % l,
            d: 0.1,
            vs: vs(v % l),
            time: lap * 100.0 + i as f64 * 0.04,
            ..ProjOppPoint::default()
        })
        .collect();
    ProjOppTraj {
        lapcount: lap,
        nrofpoints: detections.len() as f64,
        opp_is_on_trajectory: true,
        detections,
    }
}

fn range(from: f64, to: f64, step: f64) -> Vec<f64> {
    let mut v = Vec::new();
    let mut s = from;
    while s < to {
        v.push(s);
        s += step;
    }
    v
}

#[test]
fn fix_gp_prune_keeps_the_half_lap_past_the_finish_line() {
    let wp = wpnts();
    let l = wp[wp.len() - 1].s_m;
    let first = half_lap(0.5, range(25.0, 64.0, 0.13).into_iter(), l, |_| 5.0);
    let second = half_lap(1.0, range(64.0, l + 25.0, 0.13).into_iter(), l, |_| 5.0);
    let count = second.detections.len();
    let halflap_n = |fix: bool| {
        let mut node = GpOppTrajNode::with_params(
            &wp,
            GpParams {
                fix_gp_prune: fix,
                ..GpParams::default()
            },
        )
        .unwrap();
        node.on_proj_opp_traj(&first).unwrap();
        node.on_proj_opp_traj(&second).unwrap();
        node.last_updates()[0].n_train
    };
    let (off, on) = (halflap_n(false), halflap_n(true));
    assert_eq!(on, count);
    // Everything past the line is gone with the flag off, along with the thinning.
    assert!(off < count / 2, "off keeps {off} of {count}");
}

#[test]
fn fix_gp_prune_does_not_add_the_half_lap_twice() {
    let wp = wpnts();
    let l = wp[wp.len() - 1].s_m;
    // Few enough points that pruning never runs, and away from the wrap padding at either end.
    let first = half_lap(0.5, range(10.0, 30.0, 0.5).into_iter(), l, |_| 5.0);
    let second = half_lap(1.0, range(30.0, 60.0, 0.5).into_iter(), l, |_| 5.0);
    let whole_n = |fix: bool| {
        let mut node = GpOppTrajNode::with_params(
            &wp,
            GpParams {
                fix_gp_prune: fix,
                ..GpParams::default()
            },
        )
        .unwrap();
        node.on_proj_opp_traj(&first).unwrap();
        node.on_proj_opp_traj(&second).unwrap();
        node.last_updates()[1].n_train
    };
    let (a, b) = (first.detections.len(), second.detections.len());
    assert_eq!(whole_n(false), a + 2 * b);
    assert_eq!(whole_n(true), a + b);
}

#[test]
fn fix_gp_prune_keeps_the_end_of_the_track() {
    let wp = wpnts();
    let l = wp[wp.len() - 1].s_m;
    // Speed rises only in the last metre, which pruning cuts off with the flag off.
    let vs = move |s: f64| if s > l - 1.0 { 12.0 } else { 4.0 };
    let msgs = [
        half_lap(0.5, range(0.05, l / 2.0, 0.09).into_iter(), l, vs),
        half_lap(1.0, range(l / 2.0, l - 0.01, 0.09).into_iter(), l, vs),
        half_lap(1.5, range(0.02, l / 2.0, 0.09).into_iter(), l, vs),
        half_lap(2.0, range(l / 2.0, l - 0.01, 0.09).into_iter(), l, vs),
    ];
    let end_speed = |fix: bool| {
        let mut node = GpOppTrajNode::with_params(
            &wp,
            GpParams {
                fix_gp_prune: fix,
                ..GpParams::default()
            },
        )
        .unwrap();
        for m in &msgs {
            node.on_proj_opp_traj(m).unwrap();
        }
        node.oppwpnts()[node.oppwpnts().len() - 1].proj_vs_mps
    };
    let (off, on) = (end_speed(false), end_speed(true));
    assert!(on > off + 1.0, "last waypoint: off {off}, on {on}");
}

/// Drives the collector at 3 m/s until a lap count of 1, returning its messages and state.
struct Drive {
    node: OpponentTrajectoryNode,
    s: f64,
    t: f64,
    out: Vec<ProjOppTraj>,
    l: f64,
}

impl Drive {
    fn new(fix: bool) -> Self {
        let wp = wpnts();
        let l = wp[wp.len() - 1].s_m;
        let node = OpponentTrajectoryNode::new(
            &wp,
            Params {
                fix_lap_count_gap: fix,
                ..Params::default()
            },
        )
        .unwrap();
        Self {
            node,
            s: 2.0,
            t: 0.0,
            out: Vec::new(),
            l,
        }
    }

    fn tick(&mut self, visible: bool) {
        self.s += 3.0 * 0.04;
        self.t += 0.04;
        let sc = self.s % self.l;
        let obstacles = if visible {
            vec![Obstacle {
                s_start: (sc - 0.15).rem_euclid(self.l),
                s_center: sc,
                vs: 3.0,
                is_visible: true,
                ..Obstacle::default()
            }]
        } else {
            Vec::new()
        };
        self.node.on_obstacles(ObstacleArray {
            stamp: self.t,
            obstacles,
        });
        self.node
            .on_odom_frenet((sc - 2.0).rem_euclid(self.l), 0.0, 3.0, 0.0);
        let out = self.node.step(self.t);
        self.out.extend(out);
    }

    fn drive_to_lap_one(&mut self) {
        while self.node.lap_count() < 1.0 {
            self.tick(true);
        }
    }
}

#[test]
fn fix_lap_count_gap_counts_the_distance_covered() {
    let lap_after_gap = |fix: bool| {
        let mut d = Drive::new(fix);
        d.drive_to_lap_one();
        let start = d.out.len();
        let half = d.l / 4.0;
        let from = d.s;
        while d.s < from + half {
            d.tick(true);
        }
        // Over 0.5 s unseen: the collector publishes what it has.
        for _ in 0..20 {
            d.tick(false);
        }
        d.tick(true);
        let lap = d.out[start..]
            .last()
            .expect("a message on the gap")
            .lapcount;
        (lap, half / d.l)
    };
    let (off, _) = lap_after_gap(false);
    let (on, covered) = lap_after_gap(true);
    assert!((off - 1.0).abs() < 0.01, "off counts one step: {off}");
    assert!(
        (on - 1.0 - covered).abs() < 0.02,
        "on counts the distance: {on}, covered {covered}"
    );
}

#[test]
fn fix_lap_count_gap_drops_the_point_without_a_velocity() {
    let run = |fix: bool| {
        let mut d = Drive::new(fix);
        d.drive_to_lap_one();
        let start = d.out.len();
        for _ in 0..40 {
            d.tick(true);
        }
        // A 1.5 m jump in one tick, so the point is discarded and the next one has no velocity.
        d.s += 1.5;
        let from = d.s;
        while d.s < from + d.l / 2.0 + 1.0 {
            d.tick(true);
        }
        let m = d.out[start..]
            .iter()
            .find(|m| m.opp_is_on_trajectory)
            .expect("a half lap")
            .clone();
        m
    };
    let zero = |m: &ProjOppTraj| m.detections.iter().skip(1).filter(|p| p.vs == 0.0).count();
    let (off, on) = (run(false), run(true));
    assert_eq!(zero(&off), 1, "off keeps a 0 m/s sample");
    assert_eq!(zero(&on), 0, "on drops it");
    // Off also loses the oldest detection for it.
    assert!(
        on.detections[0].s < off.detections[0].s,
        "off {} on {}",
        off.detections[0].s,
        on.detections[0].s
    );
}
