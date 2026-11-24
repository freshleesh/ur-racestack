//! Per-call timing on the same inputs as `baseline/time_tools.py`. Prints `name ns_per_call`.
//! Run: taskset -c <core> target/unicorn-tools/release/examples/timing

use std::hint::black_box;
use std::path::PathBuf;
use std::time::Instant;
use unicorn_core::msgs::{LaserScan, Odom};
use unicorn_core::GlobalWaypoints;
use unicorn_tools::elrs_joy::{crsf_crc8, ElrsJoy, ElrsParams};
use unicorn_tools::frenet_odom_republisher::{FrenetOdomRepublisher, OdomInput};
use unicorn_tools::lap_analyser::LapAnalyser;
use unicorn_tools::odom_calib::online_tuner::{OnlineTunerParams, OnlineVescTuner};
use unicorn_tools::odom_calib::pipeline::{run_pipeline, OLD_DEFAULTS, WHEELBASE};
use unicorn_tools::odom_calib::{
    AckSeries, BagData, CoreSeries, ImuSeries, PoseSeries, ServoSeries,
};
use unicorn_tools::overtaking_sector_tuner::{
    interpolating_schedule, recalculate_ot_s, OtParams, OtSector, OvertakingInterpolator,
};
use unicorn_tools::pitwall::NullTelemetry;
use unicorn_tools::sector_tuner::{Sector, SectorParams, SectorTuner};
use unicorn_tools::stack_master::finish_map::pgm_to_png;
use unicorn_tools::stack_master::simple_mux::{
    DriveStamped, JoyInput, MuxFlavor, SimpleMux, SimpleMuxParams,
};

fn report(name: &str, n: u32, mut f: impl FnMut()) {
    let t = Instant::now();
    for _ in 0..n {
        f();
    }
    println!("{name} {:.1}", t.elapsed().as_nanos() as f64 / f64::from(n));
}

fn num(v: &serde_json::Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn nums(v: &serde_json::Value) -> Vec<f64> {
    v.as_array()
        .map_or_else(Vec::new, |a| a.iter().map(num).collect())
}

fn main() {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let stack = manifest.join("../../../unicorn-racing-stack");
    let m = GlobalWaypoints::load(stack.join("stack_master/maps/f/global_waypoints.json")).unwrap();
    let fixture = |n: &str| -> serde_json::Value {
        serde_json::from_slice(
            &std::fs::read(manifest.join(format!("../../baseline/fixtures/tools_{n}.json")))
                .unwrap(),
        )
        .unwrap()
    };

    // simple_mux: a fresh autodrive command, then the same with estop over 1080 clear beams.
    let cmd = DriveStamped {
        stamp_ns: 1_000_000_000_000,
        frame_id: "auto".into(),
        speed: 2.5,
        ..DriveStamped::default()
    };
    let mut mux = SimpleMux::new(MuxFlavor::Unicorn, SimpleMuxParams::default()).unwrap();
    mux.on_joy(
        JoyInput {
            axes: &[],
            buttons: &[0, 0, 0, 0, 0, 1],
        },
        0,
    );
    mux.on_drive(cmd.clone());
    report("mux_tick", 2_000_000, || {
        black_box(mux.step(1_000_000_000_000));
    });
    let mut mux = SimpleMux::new(
        MuxFlavor::Unicorn,
        SimpleMuxParams {
            use_estop: true,
            ..SimpleMuxParams::default()
        },
    )
    .unwrap();
    mux.on_joy(
        JoyInput {
            axes: &[],
            buttons: &[0, 0, 0, 0, 0, 1],
        },
        0,
    );
    mux.on_drive(cmd);
    mux.on_odom(Odom {
        vx: 3.0,
        ..Odom::default()
    });
    mux.on_scan(LaserScan {
        angle_min: -2.35,
        angle_increment: 4.7 / 1079.0,
        ranges: vec![10.0; 1080],
        ..LaserScan::default()
    });
    report("mux_tick_estop_1080", 200_000, || {
        black_box(mux.step(1_000_000_000_000));
    });

    // sector_tuner: one 2 Hz tick over the raceline, with a fresh message so the speeds stay put.
    let sec = |s, e, v| Sector {
        start: s,
        end: e,
        scaling: v,
        only_ftg: false,
        no_ftg: false,
    };
    let params = SectorParams {
        global_limit: 1.2,
        n_sectors: 3,
        sectors: vec![sec(0, 200, 0.5), sec(201, 500, 0.9), sec(501, 778, 1.3)],
        save_params: false,
        save_yaml_path: String::new(),
    };
    let mut tuner = SectorTuner::new(params);
    tuner.on_global_waypoints(m.iqp.clone());
    tuner.step().unwrap();
    tuner.on_global_waypoints(m.iqp.clone());
    report("sector_tick_778", 20_000, || {
        black_box(tuner.step().unwrap());
    });

    // Overtaking interpolation: the whole reinterpolation with both sectors flagged.
    let ot = OtParams {
        n_sectors: 2,
        yeet_factor: 1.25,
        spline_len: 30,
        ot_sector_begin: 0.5,
        sectors: vec![
            OtSector {
                start: 0,
                end: 366,
                ot_flag: true,
            },
            OtSector {
                start: 367,
                end: 777,
                ot_flag: true,
            },
        ],
        save_params: false,
        save_yaml_path: String::new(),
    };
    let schedule = interpolating_schedule(&ot, m.iqp.len()).unwrap();
    let mut node = OvertakingInterpolator::new(ot);
    node.on_global_waypoints(m.iqp.clone());
    node.on_scaled(m.iqp.clone()).unwrap();
    node.on_shortest_path(m.shortest_path.clone()).unwrap();
    let x: Vec<f64> = m.iqp.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = m.iqp.iter().map(|w| w.y_m).collect();
    let psi: Vec<f64> = m.iqp.iter().map(|w| w.psi_rad).collect();
    let conv = unicorn_core::FrenetConverter::new(&x, &y, Some(&psi)).unwrap();
    report("ot_reinterpolate", 100, || {
        let blended = node.interpolate_line(&schedule).unwrap();
        black_box(recalculate_ot_s(&blended, &conv).unwrap());
    });

    // frenet_odom_republisher: one odometry message.
    let mut rep = FrenetOdomRepublisher::new();
    rep.on_global_waypoints(&m.iqp).unwrap();
    let w = m.iqp[300];
    let msg = OdomInput {
        x: w.x_m + 0.1,
        y: w.y_m - 0.1,
        qz: 0.3f64.sin(),
        qw: 0.3f64.cos(),
        vx: 3.0,
        vy: 0.1,
        ..OdomInput::default()
    };
    report("frenet_odom", 100_000, || {
        black_box(rep.on_odom(&msg));
    });

    // lap_analyser: one Frenet odometry message mid-lap, without a lap completion.
    let mut lap = LapAnalyser::new(0);
    lap.on_waypoints(&m.iqp);
    lap.on_odom_xy(1.0, 2.0);
    report("lap_frenet_odom", 200_000, || {
        black_box(
            lap.on_frenet_odom(30.0, 0.1, 1_000_000_000, &mut NullTelemetry)
                .unwrap(),
        );
    });

    // elrs_joy: one tick carrying one valid RC frame.
    let mut payload = vec![0u8; 22];
    let mut bits = 0usize;
    for ch in [
        1200u32, 900, 1100, 1100, 992, 992, 1500, 992, 992, 992, 992, 992, 992, 992, 992, 992,
    ] {
        for b in 0..11 {
            if ch >> b & 1 == 1 {
                payload[bits / 8] |= 1 << (bits % 8);
            }
            bits += 1;
        }
    }
    let mut body = vec![0x16u8];
    body.extend_from_slice(&payload);
    let crc = crsf_crc8(&body);
    let mut frame = vec![0xC8u8, 24];
    frame.extend_from_slice(&body);
    frame.push(crc);
    let mut elrs = ElrsJoy::new(ElrsParams::default(), 1000.0).unwrap();
    elrs.spin_once(&frame, 1000.3);
    let mut now = 1000.31;
    report("elrs_spin_one_frame", 1_000_000, || {
        now += 0.0001;
        black_box(elrs.spin_once(&frame, now).published_joy);
    });

    // odom_calib: the whole offline pipeline, and the online tuner's ticks.
    let f = fixture("odom_calib");
    let b = &f["bag"];
    let pose = |p: &serde_json::Value| PoseSeries {
        t: nums(&p["t"]),
        x: nums(&p["x"]),
        y: nums(&p["y"]),
        yaw: nums(&p["yaw"]),
    };
    let data = BagData {
        duration: num(&b["duration"]),
        gt: pose(&b["gt"]),
        vo: pose(&b["vo"]),
        core: CoreSeries {
            t: nums(&b["core"]["t"]),
            erpm: nums(&b["core"]["erpm"]),
        },
        servo: ServoSeries {
            t: nums(&b["servo"]["t"]),
            servo: nums(&b["servo"]["servo"]),
        },
        imu: ImuSeries {
            t: nums(&b["imu"]["t"]),
            yaw: nums(&b["imu"]["yaw"]),
            gyro_z: nums(&b["imu"]["gyro_z"]),
        },
        ack: AckSeries {
            t: nums(&b["ack"]["t"]),
            ack_steer: nums(&b["ack"]["ack_steer"]),
        },
    };
    report("odom_calib_pipeline", 3, || {
        black_box(
            run_pipeline("bag.mcap", &data, OLD_DEFAULTS, WHEELBASE, true)
                .unwrap()
                .speed
                .gain,
        );
    });

    let on = fixture("online");
    let events = on["cases"]["normal"]["events"].as_array().unwrap();
    let mut spent = 0u128;
    let mut ticks = 0u32;
    for _ in 0..5 {
        let mut tuner = OnlineVescTuner::new(OnlineTunerParams::default());
        for e in events {
            let t = ((num(&e[1]) * 1e9).round_ties_even() as i64) as f64 * 1e-9;
            match e[0].as_str().unwrap() {
                "odom" => {
                    let yaw = num(&e[5]);
                    let (qz, qw) = ((yaw / 2.0).sin(), (yaw / 2.0).cos());
                    tuner.on_odom(
                        t,
                        num(&e[2]),
                        num(&e[3]),
                        num(&e[4]),
                        (2.0 * qw * qz).atan2(1.0 - 2.0 * qz * qz),
                    );
                }
                "core" => tuner.on_core(t, num(&e[2])),
                "servo" => tuner.on_servo(t, num(&e[2])),
                _ => {
                    let start = Instant::now();
                    black_box(tuner.on_tick(t, &mut NullTelemetry));
                    spent += start.elapsed().as_nanos();
                    ticks += 1;
                }
            }
        }
    }
    println!("online_tick {:.1}", spent as f64 / f64::from(ticks));

    let pgm = std::fs::read(stack.join("stack_master/maps/f/f.pgm")).unwrap();
    report("pgm_to_png_f", 20, || {
        black_box(pgm_to_png(&pgm).unwrap());
    });
}
