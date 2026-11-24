//! The driver builds, and reports a setup error (instead of panicking) without a stack map.

use unicorn_zoo::testing::default_track;
use unicorn_zoo::{DriverSpec, SlotCtx};
use unicorn_zoo_stack::build_any_driver;

#[test]
fn builds_with_defaults_and_overrides() {
    let (d, echo) = build_any_driver(&DriverSpec::parse("unicorn").unwrap()).unwrap();
    assert_eq!(d.detector_name(), Some("abd_kf"));
    assert_eq!(echo["ot_sectors"], "shipped");
    let (d, echo) = build_any_driver(
        &DriverSpec::parse(
            r#"unicorn:{"fixes":"recommended","detector":"oracle","ot_planner":"sqp"}"#,
        )
        .unwrap(),
    )
    .unwrap();
    assert_eq!(d.detector_name(), Some("oracle"));
    assert_eq!(echo["ot_planner"], "sqp");
    assert!(echo["fixes"]
        .as_array()
        .unwrap()
        .iter()
        .any(|f| f == "fix_l1_lateral_limit"));
    assert!(build_any_driver(&DriverSpec::parse(r#"unicorn:{"bogus":1}"#).unwrap()).is_err());
    // Other names go to the zoo registry.
    assert!(build_any_driver(&DriverSpec::parse("mpc").unwrap()).is_ok());
}

#[test]
fn missing_stack_map_is_a_setup_error() {
    let t = default_track();
    let (mut d, _) = build_any_driver(&DriverSpec::parse("unicorn").unwrap()).unwrap();
    let veh = unicorn_sim::VehicleParams::default();
    d.reset(&SlotCtx {
        vehicle: &veh,
        refline: &t.refline,
        track_name: "stadium",
        dt: 0.02,
        seed: 0,
        laser_x: 0.27,
        prior_map: Some(&t.map),
        track_dir: None,
    });
    let e = d.diagnostics().error.expect("setup error");
    assert!(e.contains("stack map"), "{e}");
}
