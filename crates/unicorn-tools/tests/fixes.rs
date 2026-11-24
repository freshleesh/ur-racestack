//! Each `fix_*` flag: the recorded failing input misbehaves with the flag off and not with it on.

mod common;
use common::*;
use std::cell::Cell;
use unicorn_core::Wpnt;
use unicorn_tools::elrs_joy::{crsf_crc8, ElrsJoy, ElrsParams};
use unicorn_tools::lap_analyser::{LapAnalyser, LapAnalyserParams, LapError};
use unicorn_tools::overtaking_sector_tuner::{OtParams, OvertakingInterpolator};
use unicorn_tools::pitwall::NullTelemetry;
use unicorn_tools::sector_tuner::{SectorFixes, SectorParams, SectorTuner};
use unicorn_tools::stack_master::global_velocity_planner::{
    VelProfileInput, VelProfilePlanner, VelocityPlanner,
};
use unicorn_tools::stack_master::vesc_calibration::{VescCalibParams, VescCalibration};

const SPEED: &str = "speed_sector_tuner:\n  ros__parameters:\n    global_limit: 1.0\n    n_sectors: 2\n    Sector0: {start: 0, end: 348, scaling: 0.9}\n    Sector1: {start: 349, end: 778, scaling: 0.9}\n";

fn tuner(fix: bool) -> SectorTuner {
    SectorTuner::with_fixes(
        SectorParams::from_yaml(SPEED).unwrap(),
        SectorFixes {
            fix_sector_compounding: fix,
        },
    )
}

/// Peak speed relative to the raceline's, away from the blend at the sector joint.
fn ratio(out: &[Wpnt], base: &[Wpnt]) -> f64 {
    let peak = |w: &[Wpnt]| w.iter().map(|p| p.vx_mps).fold(f64::MIN, f64::max);
    peak(out) / peak(base)
}

#[test]
fn sector_compounding_scaled_line() {
    let wp = iqp();
    let run = |fix: bool, op: &str| {
        let mut t = tuner(fix);
        t.on_global_waypoints(wp.clone());
        let mut r = Vec::new();
        for _ in 0..4 {
            r.push(ratio(t.step().unwrap().unwrap(), &wp));
        }
        if op == "update_map" {
            t.on_global_waypoints(wp.clone());
            r.clear();
            r.push(ratio(t.step().unwrap().unwrap(), &wp));
            t.on_update_map();
            r.push(ratio(t.step().unwrap().unwrap(), &wp));
            r.push(ratio(t.step().unwrap().unwrap(), &wp));
        }
        r
    };
    let off = run(false, "first");
    println!("first message, scaling 0.9: off {off:.4?}");
    assert!(
        (off[3] - 0.9f64.powi(4)).abs() < 1e-9,
        "the recorded defect: {off:?}"
    );
    for (fix, n) in [(true, 4), (true, 3)] {
        let on = run(fix, if n == 3 { "update_map" } else { "first" });
        println!("flag on: {on:.4?}");
        assert!(on.iter().all(|r| (r - 0.9).abs() < 1e-12), "{on:?}");
    }
    let off = run(false, "update_map");
    assert!(
        off[2] < 0.82,
        "update_map also compounds with the flag off: {off:?}"
    );
}

/// The chain integration-race reported: the overtaking line freezes what the tuner published when
/// it first interpolated, whichever tick that was.
#[test]
fn sector_compounding_overtaking_chain() {
    let m = map_waypoints();
    let ot_yaml = read_map_text(&map_file("ot_sectors.yaml"));
    let run = |fix: bool, ticks_before_ot: usize| {
        let mut t = tuner(fix);
        let mut ot = OvertakingInterpolator::new(OtParams::from_yaml(&ot_yaml).unwrap());
        t.on_global_waypoints(m.iqp.clone());
        ot.on_global_waypoints(m.iqp.clone());
        ot.on_shortest_path(m.shortest_path.clone()).unwrap();
        let mut last = 0.0;
        for tick in 0..12 {
            // The republisher's next message arrives after 2 s, or 4 ticks at 2 Hz.
            if tick == 4 {
                t.on_global_waypoints(m.iqp.clone());
                ot.on_global_waypoints(m.iqp.clone());
            }
            let scaled = t.step().unwrap().unwrap().to_vec();
            ot.on_scaled(scaled).unwrap();
            if tick >= ticks_before_ot {
                if let Some(w) = ot.step().unwrap() {
                    last = ratio(w, &m.iqp);
                }
            }
        }
        last
    };
    let (mut lo_off, mut lo_on) = (f64::MAX, f64::MAX);
    for phase in 0..4 {
        let (off, on) = (run(false, phase), run(true, phase));
        println!("OT line ratio, OT starting at tick {phase}: off {off:.4}, on {on:.4}");
        lo_off = lo_off.min(off);
        lo_on = lo_on.min(on);
        assert!((on - 0.9).abs() < 2e-3, "flag on: {on}");
    }
    assert!(
        lo_off < 0.82,
        "the recorded defect should show with the flag off: {lo_off}"
    );
    assert!(lo_on > 0.89);
}

struct Counting<'a>(&'a Cell<u32>);

impl VelProfilePlanner for Counting<'_> {
    fn calc_vel_profile(&self, i: &VelProfileInput<'_>) -> Result<Vec<f64>, String> {
        self.0.set(self.0.get() + 1);
        Ok(vec![3.0; i.kappa.len()])
    }
}

#[test]
fn velocity_feedback_ends_the_loop() {
    let dir = stack_root().join("stack_master/config/SIM");
    let wp = iqp();
    for (fix, expected_runs) in [(false, 21), (true, 1)] {
        let mut p = VelocityPlanner::from_config_dir(&dir).unwrap();
        p.fix_velocity_feedback = fix;
        let calls = Cell::new(0);
        let seam = Counting(&calls);
        // Each output comes straight back, as the node's own subscription delivers it.
        let mut msg = p.on_message(wp.clone(), &seam).unwrap();
        for _ in 0..20 {
            if let Some(out) = msg.take() {
                msg = p.on_message(out, &seam).unwrap();
            }
        }
        assert_eq!(calls.get(), expected_runs, "fix={fix}");
    }
    // New input is still planned, including the raw line again after our own output.
    let mut p = VelocityPlanner::from_config_dir(&dir).unwrap();
    p.fix_velocity_feedback = true;
    let calls = Cell::new(0);
    let seam = Counting(&calls);
    let out = p.on_message(wp.clone(), &seam).unwrap().unwrap();
    assert!(out.iter().all(|w| w.vx_mps == 3.0));
    assert!(p.on_message(out, &seam).unwrap().is_none());
    assert!(p.on_message(wp, &seam).unwrap().is_some());
    assert_eq!(calls.get(), 2);
}

fn calib(fix: bool, cmd_speed: f64) -> VescCalibration {
    VescCalibration::new(VescCalibParams {
        cmd_speed,
        fix_calibration_abort: fix,
        ..VescCalibParams::default()
    })
}

#[test]
fn calibration_abort_zeroes_at_once() {
    const AUTO: [i32; 6] = [0, 0, 0, 0, 0, 1];
    const HUMAN: [i32; 6] = [0, 0, 0, 0, 1, 0];
    let mut held = Vec::new();
    for fix in [false, true] {
        let mut c = calib(fix, 2.0);
        let mut t = 0.0;
        c.on_joy(&AUTO, t, &mut NullTelemetry);
        // Ramp for 0.25 s, then the deadman.
        while c.next_wake() <= 0.25 {
            t = c.next_wake();
            c.step(t, &mut NullTelemetry);
        }
        t = 0.25;
        c.on_joy(&HUMAN, t, &mut NullTelemetry);
        let at_abort = c.cmd_tick(&mut NullTelemetry).0;
        // When the command first reads zero, sampling at each wake of the sequence.
        let mut zero_at = if at_abort == 0.0 { Some(t) } else { None };
        while c.running() {
            t = c.next_wake();
            c.step(t, &mut NullTelemetry);
            if zero_at.is_none() && c.cmd_tick(&mut NullTelemetry).0 == 0.0 {
                zero_at = Some(t);
            }
        }
        let zero_at = zero_at.unwrap();
        println!(
            "abort at 0.25 s: fix={fix}, command at abort {at_abort}, zero from {zero_at:.2} s"
        );
        held.push((at_abort, zero_at));
        assert!(c.last_results().is_none());
    }
    assert!(
        held[0].0 > 0.5 && held[0].1 > 2.5,
        "the recorded defect: {held:?}"
    );
    assert_eq!(held[1], (0.0, 0.25));
}

#[test]
fn calibration_nan_setpoint_is_zero() {
    let off = calib(false, f64::NAN);
    let on = calib(true, f64::NAN);
    let manual = |c: &mut VescCalibration| {
        c.set_manual_enable(true);
        c.cmd_tick(&mut NullTelemetry).0
    };
    let (mut off, mut on) = (off, on);
    assert_eq!(manual(&mut off), 3.0, "the recorded defect");
    assert_eq!(manual(&mut on), 0.0);
    // A run started on the NaN setpoint must not ramp to the cap either.
    on.set_manual_enable(false);
    on.on_joy(&[0, 0, 0, 0, 0, 1], 0.0, &mut NullTelemetry);
    let mut t;
    let mut peak: f64 = 0.0;
    while on.running() {
        t = on.next_wake();
        on.step(t, &mut NullTelemetry);
        peak = peak.max(on.cmd_tick(&mut NullTelemetry).0.abs());
    }
    assert_eq!(peak, 0.0);
    // A real setpoint and the caps are unchanged.
    assert_eq!(manual(&mut calib(true, 9.0)), 3.0);
    assert_eq!(manual(&mut calib(true, 1.5)), 1.5);
}

fn frame(ch0: i32, rb: i32) -> Vec<u8> {
    let mut ch = [992; 16];
    (ch[0], ch[1], ch[3], ch[6]) = (ch0, 900, 1100, rb);
    let mut payload = vec![0u8; 22];
    let mut bit = 0;
    for c in ch {
        for b in 0..11 {
            if c >> b & 1 == 1 {
                payload[bit / 8] |= 1 << (bit % 8);
            }
            bit += 1;
        }
    }
    let mut body = vec![0x16u8];
    body.extend(payload);
    let crc = crsf_crc8(&body);
    let mut out = vec![0xC8, 24];
    out.extend(body);
    out.push(crc);
    out
}

#[test]
fn elrs_relink_passes_the_guards() {
    for fix in [false, true] {
        let mut n = ElrsJoy::new(
            ElrsParams {
                fix_elrs_relink: fix,
                ..ElrsParams::default()
            },
            0.0,
        )
        .unwrap();
        let mut now = 0.0;
        let mut tick = |n: &mut ElrsJoy, bytes: &[u8]| {
            now += 0.01;
            let out = n.spin_once(bytes, now);
            out.published_joy.then(|| n.joy().buttons[5])
        };
        for _ in 0..40 {
            tick(&mut n, &frame(992, 1500));
        }
        for _ in 0..5 {
            assert_eq!(
                tick(&mut n, &frame(992, 300)),
                Some(1),
                "RB accepted before the loss"
            );
        }
        for _ in 0..60 {
            tick(&mut n, &[]);
        }
        assert!(!n.connected());
        // Relink with RB still down and the steering jumped: a garbage-like first frame.
        let after: Vec<_> = (0..30)
            .filter_map(|_| tick(&mut n, &frame(1500, 300)))
            .collect();
        let blocks = n.counters().rb_block_stability_total + n.counters().rb_block_jerk_total;
        println!(
            "relink fix={fix}: RB after relink {:?}.., blocks {blocks}",
            &after[..3]
        );
        if fix {
            assert!(after.iter().all(|&b| b == 0), "{after:?}");
            assert!(blocks > 0);
            // A real release and press still works once the history is clean.
            for _ in 0..12 {
                tick(&mut n, &frame(1500, 1500));
            }
            assert_eq!(tick(&mut n, &frame(1500, 300)), Some(1));
        } else {
            assert!(
                after.iter().all(|&b| b == 1),
                "the recorded defect: {after:?}"
            );
            assert_eq!(blocks, 0);
        }
    }
}

fn lap(fix: bool) -> LapAnalyser {
    let mut a = LapAnalyser::with_params(
        0,
        LapAnalyserParams {
            fix_lap_accumulators: fix,
        },
    );
    a.on_waypoints(&iqp());
    a
}

#[test]
fn lap_one_excludes_what_came_before_it() {
    let mut avg = Vec::new();
    for fix in [false, true] {
        let mut a = lap(fix);
        let mut ev = None;
        let mut t = 0;
        let mut feed = |a: &mut LapAnalyser, s: f64, d: f64| {
            t += 20_000_000;
            a.on_frenet_odom(s, d, t, &mut NullTelemetry).unwrap()
        };
        // Before the first pass the car is 1 m off line; the lap itself is at 0.1 m.
        for s in [10.0, 20.0, 30.0, 40.0] {
            feed(&mut a, s, 1.0);
        }
        feed(&mut a, 1.0, 0.1);
        for s in [10.0, 20.0, 30.0, 40.0, 50.0, 60.0] {
            feed(&mut a, s, 0.1);
        }
        if let Some(e) = feed(&mut a, 1.0, 0.1) {
            ev = Some(e);
        }
        let l = ev.unwrap().lap;
        println!(
            "lap 1 fix={fix}: avg {} max {}",
            l.average_lateral_error_to_global_waypoints, l.max_lateral_error_to_global_waypoints
        );
        avg.push((
            l.average_lateral_error_to_global_waypoints,
            l.max_lateral_error_to_global_waypoints,
        ));
    }
    assert!(
        avg[0].0 > 0.4 && avg[0].1 == 1.0,
        "the recorded defect: {avg:?}"
    );
    assert_close(avg[1].0, 0.1, 1e-12, "average");
    assert_close(avg[1].1, 0.1, 0.0, "max");
}

#[test]
fn lap_consecutive_wraps_do_not_divide_by_zero() {
    for fix in [false, true] {
        let mut a = lap(fix);
        let f =
            |a: &mut LapAnalyser, s: f64, t: i64| a.on_frenet_odom(s, 0.1, t, &mut NullTelemetry);
        f(&mut a, 50.0, 1).unwrap();
        a.on_start_log();
        f(&mut a, 40.0, 2).unwrap();
        let r = f(&mut a, 30.0, 3);
        if fix {
            let l = r.unwrap().unwrap().lap;
            assert_close(
                l.average_lateral_error_to_global_waypoints,
                0.1,
                0.0,
                "average",
            );
        } else {
            assert_eq!(
                r.unwrap_err(),
                LapError::NoDatapoints,
                "the recorded defect"
            );
        }
    }
}
