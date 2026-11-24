//! Closed-loop smoke test for every registered driver on the synthetic stadium.

use unicorn_zoo::testing::{default_track, drive};
use unicorn_zoo::{build_driver, DriverSpec, DRIVER_NAMES};

#[test]
fn every_driver_laps_the_stadium_without_crashing() {
    let track = default_track();
    let lap = track.refline.length;
    let mut failures = Vec::new();
    for name in DRIVER_NAMES {
        let (mut d, _) = build_driver(&DriverSpec::parse(name).unwrap()).unwrap();
        let r = drive(&mut d, &track, 30.0, 7);
        eprintln!(
            "{name:12} progress {:6.1} m  collided {}  max|d| {:.2}",
            r.progress, r.collided, r.max_abs_d
        );
        // Slowest defaults (wall follow at 1.5 m/s) cover ~45 m in 30 s.
        if r.collided || r.progress < 0.8 * lap {
            failures.push(format!("{name}: {r:?}"));
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn trackers_stay_near_the_line() {
    let track = default_track();
    for name in ["map", "pp", "stanley", "mppi"] {
        let (mut d, _) = build_driver(&DriverSpec::parse(name).unwrap()).unwrap();
        let r = drive(&mut d, &track, 25.0, 3);
        assert!(!r.collided, "{name}: {r:?}");
        assert!(r.progress > track.refline.length, "{name}: {r:?}");
        assert!(r.max_abs_d < 0.7, "{name}: {r:?}");
    }
}

#[test]
fn mppi_is_deterministic_for_a_seed_and_independent_of_threads() {
    let track = default_track();
    let run = |params: &str| {
        let (mut d, _) =
            build_driver(&DriverSpec::parse(&format!("mppi:{params}")).unwrap()).unwrap();
        drive(&mut d, &track, 4.0, 11)
    };
    let a = run(r#"{"samples":128}"#);
    let b = run(r#"{"samples":128}"#);
    let c = run(r#"{"samples":128,"parallel":false}"#);
    assert_eq!(a.progress.to_bits(), b.progress.to_bits());
    assert_eq!(a.progress.to_bits(), c.progress.to_bits());
}
