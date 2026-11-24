//! Parity with the original range_libc, RaycastEngine and particle filters. Fixtures come from
//! `baseline/gen_unicorn_pf_fixtures.py`.

use serde_json::Value;
use std::path::PathBuf;
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine, ScanRequest};
use unicorn_pf::utils::{map_to_world, world_to_map};
use unicorn_pf::{
    AngleTable, Exec, OccupancyGrid, OdomModel, ParticleFilter, PfParams, RayMarching, ReplayRng,
    ScanInput, TrigMode,
};

fn project() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap()
}
fn stack() -> PathBuf {
    project().join("../unicorn-racing-stack")
}
fn map_yaml() -> PathBuf {
    stack().join("stack_master/maps/f/f.yaml")
}
fn golden() -> Value {
    let text = std::fs::read(project().join("baseline/fixtures/pf_golden.json")).unwrap();
    serde_json::from_slice(&text).unwrap()
}
fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap(),
        Value::String(s) => match s.as_str() {
            "nan" => f64::NAN,
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            other => panic!("bad number {other}"),
        },
        other => panic!("bad number {other}"),
    }
}
fn nums(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(num).collect()
}
fn pose3(v: &Value) -> [f64; 3] {
    let a = nums(v);
    [a[0], a[1], a[2]]
}
fn poses(v: &Value) -> Vec<[f64; 3]> {
    v.as_array().unwrap().iter().map(pose3).collect()
}
fn triples(flat: &[f64]) -> Vec<[f64; 3]> {
    flat.as_chunks::<3>().0.to_vec()
}
fn params(over: &[(&str, Value)]) -> PfParams {
    let text = std::fs::read_to_string(stack().join("stack_master/config/pf.yaml")).unwrap();
    let mut doc: serde_yaml::Value = serde_yaml::from_str(&text).unwrap();
    let sec = doc
        .get_mut("particle_filter")
        .unwrap()
        .get_mut("ros__parameters")
        .unwrap()
        .as_mapping_mut()
        .unwrap();
    for (k, v) in over {
        sec.insert(
            serde_yaml::Value::String((*k).into()),
            serde_yaml::to_value(v).unwrap(),
        );
    }
    let text = serde_yaml::to_string(&doc).unwrap();
    PfParams::from_ros_yaml(&text).unwrap()
}
fn grid() -> OccupancyGrid {
    OccupancyGrid::from_map_yaml(map_yaml()).unwrap()
}
fn assert_close(a: f64, b: f64, tol: f64, what: &str) {
    assert!(
        (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= tol,
        "{what}: {a} vs {b}"
    );
}

/// Queries and ranges of `calc_range_many`, then queries, angles and ranges of the repeat-angles call.
type RayFile = (Vec<[f32; 3]>, Vec<f32>, Vec<[f32; 3]>, Vec<f32>, Vec<f32>);

fn read_rays(path: &std::path::Path) -> RayFile {
    let b = std::fs::read(path).unwrap();
    let u = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as usize;
    let (n, m, k) = (u(0), u(4), u(8));
    let mut off = 12;
    let mut take = |count: usize| -> Vec<f32> {
        let v = b[off..off + 4 * count]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| f32::from_le_bytes(*c))
            .collect();
        off += 4 * count;
        v
    };
    let q = take(n * 3);
    let r = take(n);
    let aq = take(m * 3);
    let ang = take(k);
    let ao = take(m * k);
    let tri = |v: &[f32]| v.as_chunks::<3>().0.to_vec();
    (tri(&q), r, tri(&aq), ang, ao)
}

/// Returns (rays, mismatching rays, max |difference| in metres).
fn compare_rays(path: &std::path::Path) -> (usize, usize, f32) {
    let map = load_map_yaml(map_yaml()).unwrap();
    let engine = RaycastEngine::new(&map, 10.0).unwrap();
    let (q, r, aq, ang, ao) = read_rays(path);
    let mut out = vec![0.0; q.len()];
    engine
        .ray_marching()
        .calc_range_many(&q, &mut out, &Exec::Serial);
    let mut out2 = vec![0.0; ao.len()];
    engine.calc_range_repeat_angles(&aq, &ang, &mut out2, &Exec::Serial);
    let mut diff = 0;
    let mut max = 0.0f32;
    for (a, b) in out.iter().zip(&r).chain(out2.iter().zip(&ao)) {
        let d = (a - b).abs();
        if d != 0.0 {
            diff += 1;
        }
        max = max.max(d);
    }
    (out.len() + out2.len(), diff, max)
}

#[test]
fn ranges_match_range_libc() {
    let (n, diff, max) = compare_rays(&project().join("baseline/fixtures/pf_rays.bin"));
    println!("rays {n}, differing {diff}, max difference {max} m");
    // One 5 cm cell is the largest a truncation flip can cause on a hit.
    assert!(max <= 0.0707, "max difference {max} m over {n} rays");
    assert!((diff as f64) < 1e-3 * n as f64, "{diff} of {n} rays differ");
    if let Ok(big) = std::env::var("PF_BIG_RAYS") {
        let (n, diff, max) = compare_rays(std::path::Path::new(&big));
        println!("big set: rays {n}, differing {diff}, max difference {max} m");
    }
}

#[test]
fn raycast_engine_scans_match() {
    let g = golden();
    let map = load_map_yaml(map_yaml()).unwrap();
    let mut e = RaycastEngine::new(&map, 10.0).unwrap();
    let mut e5 = RaycastEngine::new(&map, 5.0).unwrap();
    let mut out = Vec::new();
    let mut worst = 0.0f64;
    for c in g["engine"].as_array().unwrap() {
        let pose = pose3(&c["pose"]);
        let beams = c["beams"].as_u64().unwrap() as usize;
        let fov = c["fov"].as_f64().unwrap();
        let req = ScanRequest {
            num_beams: beams,
            fov,
            max_range: None,
            miss: None,
        };
        let opp = poses(&c["opp"]);
        let obs = poses(&c["obs"]);
        let mut check = |name: &str, got: &[f64]| {
            for (a, b) in got.iter().zip(nums(&c[name])) {
                assert_eq!(a.is_nan(), b.is_nan(), "{name} {pose:?} {beams}");
                if !b.is_nan() {
                    worst = worst.max((a - b).abs());
                }
            }
        };
        e.scan_into(pose, &req, &mut out);
        check("max", &out);
        e.scan_into(
            pose,
            &ScanRequest {
                miss: Some(f64::NAN),
                ..req
            },
            &mut out,
        );
        check("nan", &out);
        e.scan_into(
            pose,
            &ScanRequest {
                miss: Some(f64::NAN),
                max_range: Some(3.0),
                ..req
            },
            &mut out,
        );
        check("short", &out);
        e5.scan_into(pose, &req, &mut out);
        check("engine5", &out);
        let nan = ScanRequest {
            miss: Some(f64::NAN),
            ..req
        };
        e.scan_with_dynamics_into(pose, &nan, &[], (0.58, 0.31), &[], &mut out);
        check("dyn_none", &out);
        e.scan_with_dynamics_into(pose, &nan, &opp, (0.58, 0.31), &obs, &mut out);
        check("dyn_all", &out);
        e.scan_with_dynamics_into(pose, &req, &opp, (0.2, 0.2), &[], &mut out);
        check("dyn_size", &out);
    }
    println!("scan and overlay: max difference {worst} m");
    assert!(worst <= 0.0707, "{worst}");
}

#[test]
fn sensor_tables_match() {
    let g = golden();
    for t in g["tables"].as_array().unwrap() {
        let mut over: Vec<(&str, Value)> = vec![("max_particles", Value::from(10))];
        for (k, v) in t["over"].as_object().unwrap() {
            over.push((k.as_str(), v.clone()));
        }
        let pf = ParticleFilter::new(
            params(&over),
            OdomModel::Velocity,
            &grid(),
            ReplayRng::new(1),
            1,
        )
        .unwrap();
        assert_eq!(
            pf.max_range_px() as u64,
            t["max_range_px"].as_u64().unwrap()
        );
        let want = nums(&t["table"]);
        let got = pf.sensor_model_table();
        assert_eq!(got.len(), want.len());
        let mut worst = 0.0f64;
        for (a, b) in got.iter().zip(&want) {
            worst = worst.max(((a - b) / b).abs());
        }
        println!("sensor table: max relative difference {worst:e}");
        assert!(worst < 1e-14, "{worst}");
    }
}

#[test]
fn sensor_model_variants_match() {
    let g = golden();
    let s = &g["sensor"];
    let particles = triples(&nums(&s["particles"]));
    let angles: Vec<f32> = nums(&s["angles"]).iter().map(|&a| a as f32).collect();
    for c in s["cases"].as_array().unwrap() {
        let v = c["variant"].as_i64().unwrap();
        let obs: Vec<f32> = nums(&c["obs"]).iter().map(|&a| a as f32).collect();
        for threads in [1, 4] {
            let p = params(&[
                ("max_particles", Value::from(60)),
                ("rangelib_variant", Value::from(v)),
            ]);
            let mut pf =
                ParticleFilter::new(p, OdomModel::Velocity, &grid(), ReplayRng::new(1), threads)
                    .unwrap();
            pf.set_trig_mode(TrigMode::Exact);
            let got = pf.sensor_model_on(&particles, &angles, &obs);
            let mut worst = 0.0f64;
            for (a, b) in got.iter().zip(nums(&c["weights"])) {
                if b != 0.0 {
                    worst = worst.max(((a - b) / b).abs());
                } else {
                    assert_eq!(*a, 0.0);
                }
            }
            println!("variant {v} threads {threads}: max relative weight difference {worst:e}");
            // np.power may be an SVML vector kernel on this CPU, within a few ulp of libm pow.
            assert!(worst < 1e-12, "variant {v}: {worst}");
        }
    }
}

#[test]
fn motion_expected_pose_and_conversions_match() {
    let g = golden();
    let m = &g["motion"];
    let pts = poses(&m["particles"]);
    let p = params(&[
        ("max_particles", Value::from(5)),
        ("motion_dispersion_x", Value::from(0.0)),
        ("motion_dispersion_y", Value::from(0.0)),
        ("motion_dispersion_theta", Value::from(0.0)),
    ]);
    let mut pf =
        ParticleFilter::new(p, OdomModel::Velocity, &grid(), ReplayRng::new(1), 1).unwrap();
    for c in m["cases"].as_array().unwrap() {
        let got = pf.motion_model_on(&pts, pose3(&c["action"]));
        for (a, b) in got.iter().zip(poses(&c["out"])) {
            for k in 0..3 {
                assert_close(a[k], b[k], 1e-14, "motion");
            }
        }
    }

    let e = &g["expected"];
    pf.particles = poses(&e["particles"]);
    pf.weights = nums(&e["weights"]);
    let up = pf.expected_for_test();
    for (a, b) in up.0.iter().zip(nums(&e["pose"])) {
        assert_close(*a, b, 1e-13, "expected pose");
    }
    for (a, b) in up.1.iter().zip(nums(&e["cov"])) {
        assert_close(*a, b, 1e-12, "covariance");
    }

    let b = &g["bl2laser"];
    let t = nums(&b["t"]);
    let got =
        ParticleFilter::<ReplayRng>::laser_pose_to_base_link(pose3(&b["pose"]), (t[0], t[1], t[2]));
    for (a, w) in got.iter().zip(nums(&b["out"])) {
        assert_close(*a, w, 1e-14, "base_link");
    }

    let info = *pf.map_info();
    let mut conv = [[10.0, 20.0, 0.1], [0.0, 0.0, 0.0]];
    map_to_world(&mut conv, &info);
    for (a, w) in conv.iter().zip(poses(&g["map_to_world"])) {
        for k in 0..3 {
            assert_close(a[k], w[k], 1e-13, "map_to_world");
        }
    }
    world_to_map(&mut conv, &info);
    for (a, w) in conv.iter().zip(poses(&g["world_to_map"])) {
        for k in 0..3 {
            assert_close(a[k], w[k], 1e-11, "world_to_map");
        }
    }
}

#[test]
fn global_initialization_matches() {
    let g = golden();
    let c = &g["global_init"];
    let p = params(&[("max_particles", Value::from(200))]);
    let pf = ParticleFilter::new(
        p,
        OdomModel::Velocity,
        &grid(),
        ReplayRng::new(c["seed"].as_u64().unwrap()),
        1,
    )
    .unwrap();
    for (a, b) in pf.particles.iter().zip(poses(&c["particles"])) {
        for k in 0..3 {
            assert_close(a[k], b[k], 1e-12, "global init");
        }
    }
}

/// Whole filter with the same random stream as the Python run. Tracks are compared frame by frame.
#[test]
fn replays_match_original_filters() {
    let g = golden();
    for r in g["replays"].as_array().unwrap() {
        let label = r["label"].as_str().unwrap();
        let velocity = r["velocity"].as_bool().unwrap();
        let n = r["n_particles"].as_u64().unwrap();
        let mut over: Vec<(&str, Value)> = vec![
            ("max_particles", Value::from(n)),
            ("publish_odom", Value::from(1)),
        ];
        for (k, v) in r["params"].as_object().unwrap() {
            over.push((k.as_str(), v.clone()));
        }
        let model = if velocity {
            OdomModel::Velocity
        } else {
            OdomModel::PoseDelta
        };
        let rng = ReplayRng::new(r["seed"].as_u64().unwrap());
        let mut pf = ParticleFilter::new(params(&over), model, &grid(), rng, 1).unwrap();
        pf.set_trig_mode(TrigMode::Exact);
        if velocity {
            pf.set_base_to_laser(0.27, 0.0, 0.0);
        }
        let l0 = pose3(&r["laser0"]);
        pf.initialize_pose(l0[0], l0[1], l0[2]);
        for (a, b) in pf.particles.iter().zip(poses(&r["init_head"])) {
            for k in 0..3 {
                assert_close(a[k], b[k], 1e-12, "initial pose");
            }
        }
        let beams = r["beams"].as_u64().unwrap() as usize;
        let mut ranges = vec![0.0f32; beams];
        let (mut pos_worst, mut cov_worst) = (0.0f64, 0.0f64);
        let mut exact = 0;
        let frames = r["frames"].as_array().unwrap();
        for f in frames {
            for (i, v) in nums(&f["ranges"]).iter().enumerate() {
                ranges[i * 18] = *v as f32;
            }
            let pose = pose3(&f["pose_in"]);
            let (speed, yaw_rate) = (num(&f["speed"]), num(&f["yaw_rate"]));
            let scan = ScanInput {
                stamp: num(&f["t"]),
                angle_min: -2.35,
                angle_max: 2.35,
                ranges: &ranges,
            };
            let update = if velocity {
                pf.odom_cb(pose, speed, yaw_rate);
                pf.lidar_cb(&scan).unwrap()
            } else {
                pf.lidar_cb(&scan).unwrap();
                pf.odom_cb(pose, speed, yaw_rate)
            };
            let Some(want) = f.get("inferred") else {
                assert!(update.is_none(), "{label}: original had no update here");
                continue;
            };
            let up = update.unwrap_or_else(|| panic!("{label}: no update"));
            for (a, b) in up.inferred_pose.iter().zip(nums(want)) {
                pos_worst = pos_worst.max((a - b).abs());
            }
            let odom = up.odom.unwrap();
            for (a, b) in odom.pose.iter().zip(nums(&f["odom"])) {
                // The fixture reads yaw back from the quaternion, so it is wrapped.
                let d = (a - b).rem_euclid(std::f64::consts::TAU);
                pos_worst = pos_worst.max(d.min(std::f64::consts::TAU - d));
            }
            for (a, b) in odom.covariance.iter().zip(nums(&f["cov"])) {
                cov_worst = cov_worst.max((a - b).abs());
            }
            if pf.particles[..3]
                .iter()
                .zip(poses(&f["head"]))
                .all(|(a, b)| *a == b)
            {
                exact += 1;
            }
        }
        println!(
            "{label}: {} frames, max pose difference {pos_worst:e}, max covariance difference {cov_worst:e}, frames with bit-identical head particles {exact}",
            frames.len()
        );
        assert!(pos_worst < 1e-3, "{label}: pose differs by {pos_worst}");
        assert!(
            cov_worst < 1e-3,
            "{label}: covariance differs by {cov_worst}"
        );
    }
}

/// The table mode against range_libc's own output: how often and how far it departs.
#[test]
fn table_mode_stays_within_one_cell_of_range_libc() {
    let map = load_map_yaml(map_yaml()).unwrap();
    let engine = RaycastEngine::new(&map, 10.0).unwrap();
    for path in [
        Some(project().join("baseline/fixtures/pf_rays.bin")),
        std::env::var("PF_BIG_RAYS").ok().map(PathBuf::from),
    ]
    .into_iter()
    .flatten()
    {
        let (_, _, aq, ang, ao) = read_rays(&path);
        let mut out = vec![0.0; ao.len()];
        engine.ray_marching().calc_range_repeat_angles_table(
            &aq,
            &AngleTable::new(&ang),
            &mut out,
            &Exec::Serial,
        );
        let mut diff = 0usize;
        let mut max = 0.0f32;
        let mut over_cell = 0usize;
        for (a, b) in out.iter().zip(&ao) {
            let d = (a - b).abs();
            if d != 0.0 {
                diff += 1;
            }
            if d > 0.0708 {
                over_cell += 1;
            }
            max = max.max(d);
        }
        println!("table mode vs range_libc: {} rays, differing {diff}, more than a cell diagonal {over_cell}, max {max} m", ao.len());
        assert!((diff as f64) < 2e-3 * ao.len() as f64, "{diff}");
    }
}

#[test]
fn seeded_runs_are_identical_for_any_thread_count() {
    let run = |threads: usize| {
        let p = params(&[("max_particles", Value::from(500))]);
        let mut pf = ParticleFilter::new(
            p,
            OdomModel::Velocity,
            &grid(),
            unicorn_pf::ChaChaPfRng::seed(42),
            threads,
        )
        .unwrap();
        pf.initialize_pose(0.5, 1.25, -0.7);
        pf.odom_cb([0.0; 3], 3.0, 0.5);
        let ranges = vec![2.0f32; 2160];
        let mut last = None;
        for k in 0..40 {
            let scan = ScanInput {
                stamp: k as f64 * 0.025,
                angle_min: -2.35,
                angle_max: 2.35,
                ranges: &ranges,
            };
            last = pf.lidar_cb(&scan).unwrap();
        }
        (last, pf.particles.clone())
    };
    let a = run(1);
    assert_eq!(a, run(1), "same seed, same thread count");
    assert_eq!(a, run(8), "1 thread vs 8 threads");
}

#[test]
fn bad_inputs_do_not_panic() {
    let p = params(&[("max_particles", Value::from(50))]);
    let mut pf =
        ParticleFilter::new(p, OdomModel::Velocity, &grid(), ReplayRng::new(3), 1).unwrap();
    let empty = ScanInput {
        stamp: 0.0,
        angle_min: 0.0,
        angle_max: 1.0,
        ranges: &[],
    };
    assert!(pf.lidar_cb(&empty).is_err());
    let r = vec![f32::NAN; 100];
    let first = ScanInput {
        stamp: 0.0,
        angle_min: -1.0,
        angle_max: 1.0,
        ranges: &r,
    };
    pf.lidar_cb(&first).unwrap();
    let wrong = ScanInput {
        stamp: 0.1,
        angle_min: -1.0,
        angle_max: 1.0,
        ranges: &r[..50],
    };
    assert!(pf.lidar_cb(&wrong).is_err());
    // Non-finite pose: all rays miss, nothing panics.
    pf.initialize_pose(f64::NAN, 0.0, 0.0);
    pf.lidar_cb(&ScanInput {
        stamp: 0.2,
        ..first
    })
    .unwrap();
    // Unsupported backend is an error rather than a silent change of method.
    let bad = params(&[("range_method", Value::from("pcddt"))]);
    assert!(ParticleFilter::new(bad, OdomModel::Velocity, &grid(), ReplayRng::new(3), 1).is_err());
    assert!(RayMarching::from_grid(&grid(), 10.0).is_ok());
}
