//! Times `GymBridge::step` and `ScanOverlay::scan_cb`. Same scenario and inputs as
//! `baseline/bench_gym_bridge.py`.

use std::path::PathBuf;
use std::time::Instant;
use unicorn_core::msgs::Obstacle;
use unicorn_core::GlobalWaypoints;
use unicorn_sim::dynamics::VehicleParams;
use unicorn_virtual::bridge::{BridgeParams, GymBridge};
use unicorn_virtual::scan_overlay::{ScanOverlay, ScanOverlayParams, ScanView};

fn pct(mut v: Vec<f64>, q: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q) as usize]
}

fn main() {
    let stack = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    let yaml = stack.join("stack_master/maps/f/f.yaml");
    let w = GlobalWaypoints::load(stack.join("stack_master/maps/f/global_waypoints.json"))
        .unwrap()
        .iqp[75];
    let vehicle = VehicleParams {
        mu: 1.0489,
        c_sf: 4.718,
        c_sr: 5.4562,
        lf: 0.15875,
        lr: 0.17145,
        h: 0.074,
        m: 3.47,
        i: 0.04712,
        s_min: -0.4189,
        s_max: 0.4189,
        sv_min: -3.2,
        sv_max: 3.2,
        v_switch: 7.319,
        a_max: 9.51,
        v_min: -5.0,
        v_max: 20.0,
        width: 0.2032,
        length: 0.58,
    };
    let p = BridgeParams {
        sx: w.x_m,
        sy: w.y_m,
        stheta: w.psi_rad,
        vehicle,
        num_agent: 2,
        sx1: w.x_m + 1.0,
        sy1: w.y_m + 1.5,
        stheta1: w.psi_rad,
        ..Default::default()
    };
    let t0 = Instant::now();
    let mut b = GymBridge::new(p, &yaml).unwrap();
    println!("startup {:.1} ms", t0.elapsed().as_secs_f64() * 1e3);
    b.drive_cb(0.5, 0.0);
    b.opp_drive_cb(0.3, 0.0);
    let mut times = Vec::new();
    for k in 0..2000 {
        let t0 = Instant::now();
        let tick = b.step(k as f64 * 0.0125);
        times.push(t0.elapsed().as_secs_f64() * 1e6);
        std::hint::black_box(&tick);
    }
    println!(
        "bridge step: mean {:.1} us, p50 {:.1} us, p99 {:.1} us",
        times.iter().sum::<f64>() / times.len() as f64,
        pct(times.clone(), 0.5),
        pct(times, 0.99)
    );

    let ranges = vec![5.0f32; 2160];
    let view = ScanView {
        angle_min: -2.35,
        angle_increment: 4.7 / 2159.0,
        range_max: 30.0,
        ranges: &ranges,
    };
    let mut o = ScanOverlay::new(ScanOverlayParams::default());
    o.obs_cb(
        "/sim/dynamic_obstacles",
        &[Obstacle {
            x_m: 2.0,
            y_m: 0.5,
            size: 0.2,
            ..Default::default()
        }],
        0.0,
    );
    o.obs_cb(
        "/sim/static_obstacles",
        &[Obstacle {
            x_m: 3.0,
            y_m: -1.0,
            size: 0.3,
            ..Default::default()
        }],
        0.0,
    );
    let mut times = Vec::new();
    for _ in 0..2000 {
        let t0 = Instant::now();
        let out = o.scan_cb(&view, Some([0.0, 0.0, 0.1]), 0.0);
        times.push(t0.elapsed().as_secs_f64() * 1e6);
        std::hint::black_box(&out);
    }
    println!(
        "overlay: mean {:.1} us, p50 {:.1} us, p99 {:.1} us",
        times.iter().sum::<f64>() / times.len() as f64,
        pct(times.clone(), 0.5),
        pct(times, 0.99)
    );
}
