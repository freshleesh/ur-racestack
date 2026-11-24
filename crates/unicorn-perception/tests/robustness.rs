//! Hand-checked behaviour where no baseline applies: bad inputs the originals crash on or treat
//! as undefined behaviour, and the parameter and save-back code.

use unicorn_core::msgs::{LaserScan, Obstacle};
use unicorn_core::Wpnt;
use unicorn_perception::detect::{Detect, DetectParams, Transform};
use unicorn_perception::tracking::{StaticDynamic, TrackerParams};
use unicorn_perception::{CppFrenetConverter, GridFilter, PerceptionError, PolygonFilter};

const PARAMS: &str =
    "../../../unicorn-racing-stack/stack_master/config/opponent_tracker_params.yaml";

fn params_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(PARAMS)
}

fn tmp(name: &str) -> std::path::PathBuf {
    let d = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/unicorn-perception/robustness");
    std::fs::create_dir_all(&d).unwrap();
    d.join(name)
}

fn room() -> GridFilter {
    let (w, h) = (40, 40);
    let mut g = vec![255u8; w * h];
    for i in 0..w {
        g[i] = 0;
        g[(h - 1) * w + i] = 0;
        g[i * w] = 0;
        g[i * w + w - 1] = 0;
    }
    GridFilter::from_image(g, w, h, 0.1, [0.0, 0.0]).unwrap()
}

fn straight_path(n: usize) -> Vec<Wpnt> {
    (0..n)
        .map(|i| Wpnt {
            s_m: i as f64 * 0.1,
            x_m: i as f64 * 0.1,
            y_m: 2.0,
            ..Default::default()
        })
        .collect()
}

const IDENTITY: Transform = Transform {
    translation: [2.0, 2.0, 0.0],
    rotation: [0.0, 0.0, 0.0, 1.0],
};

#[test]
fn grid_rejects_non_finite_and_outside_points() {
    let g = room();
    assert!(g.is_point_inside(2.0, 2.0));
    for (x, y) in [
        (f64::NAN, 2.0),
        (2.0, f64::NAN),
        (f64::INFINITY, 2.0),
        (2.0, f64::NEG_INFINITY),
        (1e300, 2.0),
        (-1e300, 2.0),
        (-5.0, 2.0),
    ] {
        assert!(!g.is_point_inside(x, y), "({x}, {y})");
    }
    // The original truncates toward zero, so a point just left of the origin maps to column 0.
    assert_eq!(g.world_to_pixel(-0.05, 0.05), Some((0, 0)));
}

#[test]
fn grid_constructors_reject_bad_sizes() {
    assert!(GridFilter::from_image(vec![0; 5], 2, 2, 1.0, [0.0, 0.0]).is_err());
    assert!(GridFilter::from_image(vec![], 0, 0, 1.0, [0.0, 0.0]).is_err());
    assert!(GridFilter::from_occupancy_grid(&[0, 100], 3, 3, 1.0, [0.0, 0.0]).is_err());
    assert!(PolygonFilter::from_image(vec![0; 3], 2, 2).is_err());
    assert!(GridFilter::load_map_from_yaml("/nonexistent.yaml", "/nonexistent.png").is_err());
}

#[test]
fn kernel_size_below_one_is_clamped_as_in_cpp() {
    let mut g = room();
    g.set_erosion_kernel_size(0);
    assert!(g.is_point_inside(0.15, 0.15));
    g.set_erosion_kernel_size(-3);
    assert!(g.is_point_inside(0.15, 0.15));
    // Kernel 5 reaches two cells around, so the cell next to the wall is no longer free.
    g.set_erosion_kernel_size(5);
    assert!(!g.is_point_inside(0.15, 0.15));
    assert!(g.is_point_inside(0.35, 0.35));
}

#[test]
fn short_paths_are_rejected_where_cpp_aborts() {
    assert!(matches!(
        CppFrenetConverter::new(&[], true),
        Err(PerceptionError::PathTooShort(0))
    ));
    assert!(matches!(
        CppFrenetConverter::new(&straight_path(1), true),
        Err(PerceptionError::PathTooShort(1))
    ));
    assert!(CppFrenetConverter::new(&straight_path(1), false).is_ok());
    let mut det = Detect::new(DetectParams::default(), room());
    assert!(det.path_cb(&[]).is_err());
    assert!(det.path_cb(&straight_path(1)).is_err());
}

#[test]
fn detect_waits_for_scan_and_path_and_survives_bad_scans() {
    let mut det = Detect::new(DetectParams::default(), room());
    assert!(det.timer_callback(Some(&IDENTITY)).is_none());
    det.laser_cb(LaserScan {
        angle_min: -1.0,
        angle_increment: 0.01,
        ranges: vec![f64::NAN; 200],
        ..Default::default()
    });
    assert!(det.timer_callback(Some(&IDENTITY)).is_none(), "no path yet");
    det.path_cb(&straight_path(30)).unwrap();
    assert!(det
        .timer_callback(Some(&IDENTITY))
        .unwrap()
        .raw_obstacles
        .is_empty());
    for ranges in [
        vec![],
        vec![f64::INFINITY; 3],
        vec![-1.0; 10],
        vec![f64::MAX; 10],
    ] {
        det.laser_cb(LaserScan {
            angle_min: f64::NAN,
            angle_increment: f64::INFINITY,
            ranges,
            ..Default::default()
        });
        assert!(det.timer_callback(Some(&IDENTITY)).is_some());
    }
}

#[test]
fn measure_collects_on_track_points_only_when_set() {
    let scan = LaserScan {
        angle_min: 0.0,
        angle_increment: 0.01,
        ranges: vec![1.0; 20],
        ..Default::default()
    };
    let p = DetectParams {
        filter_kernel_size: 1,
        ..Default::default()
    };
    let mut det = Detect::new(p.clone(), room());
    det.path_cb(&straight_path(30)).unwrap();
    det.laser_cb(scan.clone());
    assert!(det
        .timer_callback(Some(&IDENTITY))
        .unwrap()
        .on_track_points
        .is_empty());

    let mut det = Detect::new(DetectParams { measure: true, ..p }, room());
    det.path_cb(&straight_path(30)).unwrap();
    det.laser_cb(scan);
    assert_eq!(
        det.timer_callback(Some(&IDENTITY))
            .unwrap()
            .on_track_points
            .len(),
        20
    );
}

#[test]
fn dyn_params_update_detection() {
    let mut det = Detect::new(DetectParams::default(), room());
    assert!(det.dyn_param_cb("min_size_n", 3.9));
    assert_eq!(det.params.min_size_n, 3);
    assert!(det.dyn_param_cb("filter_kernel_size", 5.0));
    assert!(!det.grid().is_point_inside(0.15, 0.15));
    assert!(
        !det.dyn_param_cb("min_2_points_dist", 1.0),
        "not reconfigurable in the original"
    );
    assert!(!det.dyn_param_cb("nonsense", 1.0));
}

#[test]
fn yaml_params_match_the_file() {
    let d = DetectParams::from_yaml(params_path()).unwrap();
    assert_eq!(d.rate_detect, 40.0);
    assert_eq!(d.min_size_n, 4);
    assert_eq!(d.filter_kernel_size, 7);
    assert_eq!(d.lambda_deg, 10.0);
    let t = TrackerParams::from_yaml(params_path()).unwrap();
    assert_eq!(t.rate_tracking, 40.0);
    assert_eq!(t.ttl_dynamic, 40);
    assert!(t.noMemoryMode);
    assert_eq!(t.P_vs, 0.2);
    assert!(DetectParams::from_yaml("/nonexistent.yaml").is_err());
    assert!(
        TrackerParams::from_yaml_str("tracking: {ros__parameters: {rate_tracking: 40}}").is_err()
    );
    assert!(
        TrackerParams::from_yaml_str("tracking: {ros__parameters: {rate_tracking: 0}}").is_err()
    );
    // A block without the keys falls back to the C++ defaults.
    let p = tmp("empty.yaml");
    std::fs::write(&p, "detect: {ros__parameters: {}}\n").unwrap();
    assert_eq!(
        DetectParams::from_yaml(&p).unwrap(),
        DetectParams::default()
    );
}

#[test]
fn save_yaml_keeps_the_other_block() {
    let path = tmp("save.yaml");
    std::fs::copy(params_path(), &path).unwrap();
    let det = Detect::new(DetectParams::from_yaml(&path).unwrap(), room());
    det.save_yaml(&path).unwrap();
    let t = TrackerParams::from_yaml(&path).unwrap();
    assert_eq!(t.ttl_static, 3, "tracking block untouched");
    let again = DetectParams::from_yaml(&path).unwrap();
    assert_eq!(again.min_size_n, 4);
    assert!((again.lambda_deg - 10.0).abs() < 1e-12);

    let tracker = StaticDynamic::new(TrackerParams::from_yaml(&path).unwrap());
    tracker.save_yaml(&path).unwrap();
    assert_eq!(
        DetectParams::from_yaml(&path).unwrap().min_size_n,
        4,
        "detect block untouched"
    );
    let t2 = TrackerParams::from_yaml(&path).unwrap();
    assert_eq!(
        t2,
        TrackerParams {
            measure: false,
            from_bag: false,
            ..t
        }
    );

    let fresh = tmp("fresh.yaml");
    let _ = std::fs::remove_file(&fresh);
    det.save_yaml(&fresh).unwrap();
    assert_eq!(
        DetectParams::from_yaml(&fresh).unwrap().filter_kernel_size,
        7
    );
}

fn tracker(ticks_ready: bool) -> StaticDynamic {
    let mut t = StaticDynamic::new(TrackerParams::from_yaml(params_path()).unwrap());
    t.path_callback(&straight_path(100)).unwrap();
    if ticks_ready {
        t.car_state_callback(0.0);
        t.car_state_glob_callback(0.0, 2.0, 0.0);
        t.obstacle_callback(0.0, &[]);
    }
    t
}

#[test]
fn tracker_waits_for_every_input() {
    let mut t = StaticDynamic::new(TrackerParams::from_yaml(params_path()).unwrap());
    assert!(t.timer_callback().is_none());
    assert!(t.path_callback(&[]).is_err());
    assert!(t.path_callback(&straight_path(1)).is_err());
    t.path_callback(&straight_path(100)).unwrap();
    assert!(t.timer_callback().is_none());
    t.car_state_callback(0.0);
    assert!(t.timer_callback().is_none());
    t.car_state_glob_callback(0.0, 2.0, 0.0);
    assert!(t.timer_callback().is_none());
    t.obstacle_callback(0.0, &[]);
    assert!(t.timer_callback().is_some());
}

#[test]
fn second_path_is_ignored_as_in_python() {
    let mut t = tracker(true);
    t.path_callback(&straight_path(50)).unwrap();
    t.obstacle_callback(
        1.0,
        &[Obstacle {
            s_center: 9.0,
            size: 0.4,
            ..Default::default()
        }],
    );
    t.timer_callback();
    // s = 9 lies past the shorter path's end, but the first path (length 9.9) is still in force.
    assert!((t.output().raw_obstacles[0].x_m - 9.0).abs() < 1e-9);
}

#[test]
fn field_of_view_does_not_panic_where_python_raises() {
    let mut p = TrackerParams::from_yaml(params_path()).unwrap();
    p.noMemoryMode = false;
    p.ttl_static = 100;
    let mut t = StaticDynamic::new(p);
    t.path_callback(&straight_path(100)).unwrap();
    // The car sits exactly on the mean of a static obstacle (zero-length vector, NaN angle), and
    // scans are missing, empty or a single beam.
    t.car_state_callback(1.0);
    t.car_state_glob_callback(4.0, 2.0, 0.0);
    let obs = [Obstacle {
        s_center: 4.0,
        size: 0.4,
        ..Default::default()
    }];
    for k in 0..10 {
        t.obstacle_callback(k as f64, &obs);
        t.timer_callback();
    }
    t.obstacle_callback(10.0, &[]);
    t.timer_callback(); // no scan yet
    t.scans_callback(&[]);
    t.timer_callback();
    t.scans_callback(&[1.0]);
    t.timer_callback();
    t.scans_callback(&[f64::NAN; 1080]);
    t.timer_callback();
    assert_eq!(t.tracked_obstacles().len(), 1);
}

#[test]
fn tracker_survives_non_finite_measurements() {
    let mut t = tracker(true);
    for k in 0..20 {
        let obs = [
            Obstacle {
                s_center: f64::NAN,
                d_center: 0.0,
                size: 0.4,
                ..Default::default()
            },
            Obstacle {
                s_center: 1.0,
                d_center: f64::INFINITY,
                size: 0.4,
                ..Default::default()
            },
        ];
        t.obstacle_callback(k as f64, &obs);
        t.timer_callback();
    }
}

#[test]
fn identical_duplicates_keep_only_the_nearest_match() {
    let mut t = tracker(true);
    let o = Obstacle {
        s_center: 5.0,
        size: 0.4,
        ..Default::default()
    };
    t.obstacle_callback(0.0, &[o.clone(), o.clone()]);
    t.timer_callback();
    assert_eq!(t.tracked_obstacles().len(), 2);
    t.obstacle_callback(1.0, &[o]);
    t.timer_callback();
    let ids: Vec<i32> = t.tracked_obstacles().iter().map(|o| o.id).collect();
    assert_eq!(ids, vec![1, 2]);
    assert_eq!(
        t.tracked_obstacles()[0].nb_meas,
        1,
        "first track takes the measurement"
    );
    assert_eq!(t.tracked_obstacles()[1].nb_meas, 0);
}
