//! Bad external input must not panic.

use unicorn_core::msgs::Obstacle;
use unicorn_pf::ReplayRng;
use unicorn_virtual::bridge::{BridgeError, BridgeParams, GymBridge};
use unicorn_virtual::dynamic_obstacle_publisher::{
    load_csv, DynamicObstacleParams, DynamicObstaclePublisher,
};
use unicorn_virtual::follow_the_gap::FollowTheGap;
use unicorn_virtual::obstacle_publisher::{ObstaclePublisher, ObstaclePublisherParams};
use unicorn_virtual::opponent_controller::{OpponentController, OpponentControllerParams};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};

#[test]
fn follow_the_gap_survives_degenerate_scans() {
    let f = FollowTheGap::new(30, 10.0, 0, 2.0);
    for ranges in [
        &[][..],
        &[1.0][..],
        &[1.0, 2.0][..],
        &[f64::NAN; 5][..],
        &[f64::NEG_INFINITY; 5][..],
    ] {
        let (speed, steer) = f.process(ranges, -2.0, 0.01, 2.0);
        assert!(speed.is_finite() && steer.is_finite());
    }
    let offset = FollowTheGap::new(3, 10.0, 100, 2.0);
    assert_eq!(offset.process(&[5.0; 20], -2.0, 0.01, 2.0).1, 0.0);
}

#[test]
fn controller_without_inputs_stays_silent() {
    for mode in ["manual", "path", "ftg", "bogus"] {
        let mut c = OpponentController::new(OpponentControllerParams {
            mode: mode.into(),
            ..Default::default()
        });
        assert!(c.step().is_none(), "{mode}");
    }
    let mut c = OpponentController::new(OpponentControllerParams {
        mode: "path".into(),
        map_path: "/nonexistent/map.yaml".into(),
        ..Default::default()
    });
    c.wp_cb(&[]);
    assert!(c.path_pts.is_none() && c.step().is_none());
}

#[test]
fn overlay_handles_empty_and_missing_pose() {
    let mut o = ScanOverlay::new(ScanOverlayParams::default());
    let v = ScanView {
        angle_min: 0.0,
        angle_increment: 0.1,
        range_max: 10.0,
        ranges: &[],
    };
    assert!(o.scan_cb(&v, None, 0.0).is_none());
    o.obs_cb(
        "/sim/static_obstacles",
        &[Obstacle {
            size: 0.3,
            ..Default::default()
        }],
        0.0,
    );
    // Obstacles but no pose: passthrough.
    assert!(o.scan_cb(&v, None, 0.0).is_none());
    assert_eq!(o.scan_cb(&v, Some([0.0; 3]), 0.0), Some(vec![]));
}

#[test]
fn bridge_rejects_bad_setup() {
    let p = BridgeParams {
        num_agent: 3,
        ..Default::default()
    };
    assert!(matches!(
        GymBridge::new(p, std::path::Path::new("x.yaml")),
        Err(BridgeError::NumAgents(3))
    ));
    assert!(GymBridge::new(
        BridgeParams::default(),
        std::path::Path::new("/nonexistent/x.yaml")
    )
    .is_err());
}

#[test]
fn publishers_handle_bad_input() {
    assert!(ObstaclePublisher::new(ObstaclePublisherParams::default(), &[], &[], None).is_err());
    let p = DynamicObstacleParams::default();
    assert!(load_csv("", &p).is_empty());
    assert!(load_csv("x_m,y_m\n1,not_a_number\n", &p).is_empty());
    let mut d = DynamicObstaclePublisher::with_waypoints(p, Vec::new(), ReplayRng::new(1));
    assert!(d.step().is_none());
}
