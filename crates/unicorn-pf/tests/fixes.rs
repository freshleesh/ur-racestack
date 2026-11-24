//! Each `fix_*` flag: the defect with the flag off, correct behaviour with it on.

use std::f64::consts::{PI, TAU};
use std::path::PathBuf;
use unicorn_pf::utils::MapInfo;
use unicorn_pf::{OccupancyGrid, OdomModel, ParticleFilter, PfParams, ReplayRng, ScanInput};

fn params() -> PfParams {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../unicorn-racing-stack/stack_master/config/pf.yaml");
    let mut p = PfParams::from_ros_yaml(&std::fs::read_to_string(path).unwrap()).unwrap();
    p.max_particles = 5;
    p
}

/// An open room: walls only on the border.
fn room() -> OccupancyGrid {
    let (w, h) = (800usize, 800usize);
    let mut data = vec![0i8; w * h];
    for i in 0..w {
        data[i] = 100;
        data[(h - 1) * w + i] = 100;
        data[i * w] = 100;
        data[i * w + w - 1] = 100;
    }
    let info = MapInfo {
        resolution: 0.05,
        origin_x: 0.0,
        origin_y: 0.0,
        origin_yaw: 0.0,
    };
    OccupancyGrid::new(w, h, info, data).unwrap()
}

fn filter(p: PfParams) -> ParticleFilter<ReplayRng> {
    ParticleFilter::new(p, OdomModel::Velocity, &room(), ReplayRng::new(1), 1).unwrap()
}

#[test]
fn nan_scores_as_max_range_only_with_the_flag() {
    // One particle in the open (expected range is the maximum, 200 cells) facing a no-return beam.
    let particle = [[20.0, 20.0, 0.0]];
    let angles = [0.0f32];
    let obs = [f32::NAN];
    let w = 201;

    let mut off = filter(PfParams {
        max_particles: 1,
        ..params()
    });
    let table = off.sensor_model_table().to_vec();
    let inv = 1.0 / off.params().squash_factor;
    let got = off.sensor_model_on(&particle, &angles, &obs)[0];
    // Off: read as a 0 m measurement against a 10 m expectation.
    assert!((got - table[200].powf(inv)).abs() < 1e-15, "{got}");

    let mut on = filter(PfParams {
        max_particles: 1,
        fix_pf_nan_as_max: true,
        ..params()
    });
    let got_on = on.sensor_model_on(&particle, &angles, &obs)[0];
    assert!(
        (got_on - table[200 * w + 200].powf(inv)).abs() < 1e-15,
        "{got_on}"
    );
    assert!(
        got_on > got * 2.0,
        "a miss must favour a particle that also expects a miss: {got_on} vs {got}"
    );

    // The same beam for a particle close to a wall (expected about 0.5 m): the flag must make it
    // less likely than the open-space particle, as a beam that returned nothing contradicts it.
    let near = [[39.0, 20.0, 0.0]];
    let wall_off = off.sensor_model_on(&near, &angles, &obs)[0];
    let wall_on = on.sensor_model_on(&near, &angles, &obs)[0];
    assert!(
        got_on / wall_on > got / wall_off,
        "{} vs {}",
        got_on / wall_on,
        got / wall_off
    );
}

#[test]
fn nan_as_max_goes_through_lidar_cb() {
    let mut pf = filter(PfParams {
        fix_pf_nan_as_max: true,
        ..params()
    });
    let ranges = vec![f32::NAN; 40];
    let scan = ScanInput {
        stamp: 0.0,
        angle_min: -1.0,
        angle_max: 1.0,
        ranges: &ranges,
    };
    assert!(pf.lidar_cb(&scan).unwrap().is_some());
    assert_eq!(pf.degenerate_updates(), 0);
}

fn spread() -> (Vec<[f64; 3]>, Vec<f64>) {
    (
        vec![
            [1.0, 2.0, 0.1],
            [2.0, 2.5, TAU - 0.1],
            [1.5, 1.0, 0.2],
            [1.2, 2.2, TAU - 0.2],
            [1.8, 1.4, 0.0],
        ],
        vec![0.2; 5],
    )
}

#[test]
fn covariance_goes_to_its_6x6_slots_only_with_the_flag() {
    let (particles, weights) = spread();
    let mut off = filter(params());
    off.particles = particles.clone();
    off.weights = weights.clone();
    let c = off.expected_for_test().1;
    let a = off.pose_covariance();
    assert_eq!(a[4], c[4], "off: var(y) is written over (0, 4)");
    assert_eq!(a[7], c[7], "off: (1, 1) holds cov(yaw, y)");
    assert_ne!(a[7], c[4]);

    let mut on = filter(PfParams {
        fix_pf_covariance: true,
        ..params()
    });
    on.particles = particles;
    on.weights = weights;
    let b = on.pose_covariance();
    assert_eq!(
        (b[0], b[7], b[35]),
        (c[0], c[4], c[8]),
        "var(x), var(y), var(yaw)"
    );
    assert_eq!(
        (b[1], b[6], b[5], b[30], b[11], b[31]),
        (c[1], c[3], c[2], c[6], c[5], c[7])
    );
    assert_eq!((b[4], b[14], b[21], b[28]), (0.0, 0.0, 0.0, 0.0));
}

#[test]
fn circular_mean_handles_the_wrap_only_with_the_flag() {
    let (particles, weights) = spread();
    let mut off = filter(params());
    off.particles = particles.clone();
    off.weights = weights.clone();
    let yaw_off = off.expected_for_test().0[2];
    // Headings around 0 averaged as 0..2pi numbers point the opposite way.
    assert!(
        (yaw_off - 0.4 * TAU).abs() < 1e-9 || (yaw_off - PI).abs() < 1.0,
        "{yaw_off}"
    );

    let mut on = filter(PfParams {
        fix_pf_circular_mean: true,
        ..params()
    });
    on.particles = particles;
    on.weights = weights;
    let (pose, cov) = on.expected_for_test();
    assert!(pose[2].abs() < 1e-9, "{}", pose[2]);
    // Headings span 0.4 rad, so the variance must be small; about the plain mean it is about 9.
    assert!(cov[8] < 0.05, "{}", cov[8]);
    assert!(off.expected_for_test().1[8] > 5.0);
}

/// Dead reckoning on a circle: no noise, no measurement (variant 4 with `rm`), laser ahead of the axle.
fn dead_reckoning_error(fix: bool) -> f64 {
    let p = PfParams {
        max_particles: 1,
        rangelib_variant: 4,
        motion_dispersion_x: 0.0,
        motion_dispersion_y: 0.0,
        motion_dispersion_theta: 0.0,
        fix_pf_laser_velocity: fix,
        ..params()
    };
    let mut pf = filter(p);
    let d = 0.27;
    let (v, w, dt) = (2.0, 2.0, 0.025);
    let (mut x, mut y, mut th) = (20.0, 20.0, 0.0f64);
    pf.set_base_to_laser(d, 0.0, 0.0);
    pf.initialize_pose(0.0, 0.0, 0.0);
    pf.particles = vec![[x + d, y, th]];
    pf.odom_cb([0.0; 3], v, w);
    let ranges = vec![1.0f32; 20];
    let mut worst = 0.0f64;
    for k in 0..100 {
        let scan = ScanInput {
            stamp: k as f64 * dt,
            angle_min: -1.0,
            angle_max: 1.0,
            ranges: &ranges,
        };
        let up = pf.lidar_cb(&scan).unwrap().unwrap();
        // Exact arc of the axle from k-1 to k. The first scan only sets the clock.
        if k > 0 {
            let (r, th2) = (v / w, th + w * dt);
            x += r * (th2.sin() - th.sin());
            y -= r * (th2.cos() - th.cos());
            th = th2;
        }
        let (lx, ly) = (x + d * th.cos(), y + d * th.sin());
        worst = worst.max((up.inferred_pose[0] - lx).hypot(up.inferred_pose[1] - ly));
    }
    worst
}

#[test]
fn laser_velocity_tracks_a_turning_laser_only_with_the_flag() {
    let (off, on) = (dead_reckoning_error(false), dead_reckoning_error(true));
    println!("dead reckoning over 2.5 s at 2 m/s, 2 rad/s: max laser position error {off:.3} m off, {on:.3} m on");
    assert!(off > 0.3, "{off}");
    assert!(on < off / 5.0, "{on} vs {off}");
}

#[test]
fn laser_velocity_needs_the_transform() {
    // Without base_link -> laser nothing is known about the offset, so nothing changes.
    let run = |fix: bool| {
        let mut pf = filter(PfParams {
            fix_pf_laser_velocity: fix,
            ..params()
        });
        pf.odom_cb([0.0; 3], 2.0, 2.0);
        let ranges = vec![1.0f32; 20];
        for k in 0..5 {
            let scan = ScanInput {
                stamp: k as f64 * 0.025,
                angle_min: -1.0,
                angle_max: 1.0,
                ranges: &ranges,
            };
            pf.lidar_cb(&scan).unwrap();
        }
        pf.particles.clone()
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn all_flags_off_by_default_and_read_from_yaml() {
    let p = params();
    assert!(
        !(p.fix_pf_nan_as_max
            || p.fix_pf_covariance
            || p.fix_pf_circular_mean
            || p.fix_pf_laser_velocity)
    );
    let text = "particle_filter:\n  ros__parameters:\n    angle_step: 18\n    max_particles: 10\n    max_viz_particles: 1\n    squash_factor: 2.2\n    max_range: 10\n    theta_discretization: 112\n    range_method: rm\n    rangelib_variant: 2\n    fine_timing: 0\n    publish_odom: 1\n    viz: 0\n    z_short: 0.01\n    z_max: 0.07\n    z_rand: 0.12\n    z_hit: 0.75\n    sigma_hit: 8.0\n    motion_dispersion_x: 0.05\n    motion_dispersion_y: 0.05\n    motion_dispersion_theta: 0.25\n    fix_pf_circular_mean: true\n";
    assert!(PfParams::from_ros_yaml(text).unwrap().fix_pf_circular_mean);
}

#[test]
fn skip_nan_leaves_masked_beams_out_only_with_the_flag() {
    // Two beams, the second masked (NaN): with the flag the weight equals that of the first beam
    // alone; without it the NaN is scored as a 0 m reading and changes the weight.
    let particle = [[20.0, 20.0, 0.0]];
    let mut on = filter(PfParams {
        max_particles: 1,
        fix_pf_skip_nan: true,
        ..params()
    });
    let mut off = filter(PfParams {
        max_particles: 1,
        ..params()
    });
    let both = on.sensor_model_on(&particle, &[0.0, 0.5], &[3.0, f32::NAN])[0];
    let first = on.sensor_model_on(&particle, &[0.0], &[3.0])[0];
    assert!((both - first).abs() < 1e-15, "{both} vs {first}");
    let both_off = off.sensor_model_on(&particle, &[0.0, 0.5], &[3.0, f32::NAN])[0];
    assert!((both_off - first).abs() > 1e-6, "{both_off} vs {first}");
    assert!(!params().fix_pf_skip_nan);
}

#[test]
fn skip_nan_with_every_beam_masked_keeps_equal_weights() {
    let mut pf = filter(PfParams {
        fix_pf_skip_nan: true,
        ..params()
    });
    let ranges = vec![f32::NAN; 40];
    let scan = ScanInput {
        stamp: 0.0,
        angle_min: -1.0,
        angle_max: 1.0,
        ranges: &ranges,
    };
    assert!(pf.lidar_cb(&scan).unwrap().is_some());
    assert_eq!(pf.degenerate_updates(), 0);
    let w0 = pf.weights[0];
    assert!(pf.weights.iter().all(|w| (w - w0).abs() < 1e-15));
    // A later scan with returns uses the full beam set again.
    let ranges = vec![1.0f32; 40];
    let scan = ScanInput {
        stamp: 0.025,
        angle_min: -1.0,
        angle_max: 1.0,
        ranges: &ranges,
    };
    pf.lidar_cb(&scan).unwrap();
    assert_eq!(
        pf.downsampled_angles().len(),
        40usize.div_ceil(pf.params().angle_step)
    );
}
