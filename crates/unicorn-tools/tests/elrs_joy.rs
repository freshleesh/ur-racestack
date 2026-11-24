//! CRSF parsing and the safety filters on byte streams, against `elrs_joy_node.py`. No hardware.

mod common;
use common::*;
use serde_json::Value;
use unicorn_tools::elrs_joy::*;

fn params(p: &Value) -> ElrsParams {
    let mut c = ElrsParams::default();
    let usizes = |v: &Value| {
        v.as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_u64().unwrap() as usize)
            .collect::<Vec<_>>()
    };
    if let Some(v) = p.get("enable_crc") {
        c.enable_crc = v.as_bool().unwrap();
    }
    if let Some(v) = p.get("button_joy_indices") {
        c.button_joy_indices = usizes(v);
    }
    if let Some(v) = p.get("button_crsf_channels") {
        c.button_crsf_channels = usizes(v);
    }
    if let Some(v) = p.get("button_invert") {
        c.button_invert = v
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_i64().unwrap())
            .collect();
    }
    if let Some(v) = p.get("axes_invert") {
        c.axes_invert = nums(v);
    }
    if let Some(v) = p.get("axes_cal_min") {
        c.axes_cal_min = ints(v);
    }
    if let Some(v) = p.get("axes_cal_mid") {
        c.axes_cal_mid = ints(v);
    }
    if let Some(v) = p.get("axes_cal_max") {
        c.axes_cal_max = ints(v);
    }
    if let Some(v) = p.get("deadzone") {
        c.deadzone = num(v);
    }
    c
}

#[track_caller]
fn check_joy(ours: &Joy, exp: &Value, ctx: &str) {
    max_err(&ours.axes, &nums(&exp[0]), 1e-14, ctx);
    assert_eq!(ours.buttons, ints(&exp[1]), "{ctx}");
}

#[test]
fn byte_streams_match_the_original() {
    let f = fixture("elrs");
    let mut total = 0;
    let mut published = 0;
    for sc in f["scenarios"].as_array().unwrap() {
        let name = sc["name"].as_str().unwrap();
        let mut n = ElrsJoy::new(params(&sc["params"]), 1000.0).unwrap();
        let mut ns: i64 = 1000 * 1_000_000_000;
        for (t, (bytes, rec)) in sc["ticks"]
            .as_array()
            .unwrap()
            .iter()
            .zip(sc["rec"].as_array().unwrap())
            .enumerate()
        {
            ns += 10_000_000;
            let now = ns as f64 / 1e9;
            let data: Vec<u8> = bytes
                .as_array()
                .unwrap()
                .iter()
                .map(|b| b.as_u64().unwrap() as u8)
                .collect();
            let out = n.spin_once(&data, now);
            let ctx = format!("{name} tick {t}");
            let exp_joys = rec["joys"].as_array().unwrap();
            assert_eq!(
                usize::from(out.published_joy) + usize::from(out.published_failsafe),
                exp_joys.len(),
                "{ctx}: joy count"
            );
            let mut k = 0;
            if out.published_joy {
                check_joy(n.joy(), &exp_joys[k], &ctx);
                k += 1;
                published += 1;
                assert_eq!(
                    n.channels.to_vec(),
                    ints(&rec["dbg"]),
                    "{ctx}: debug channels"
                );
            } else {
                assert!(rec["dbg"].is_null(), "{ctx}");
            }
            if out.published_failsafe {
                check_joy(n.failsafe_joy(), &exp_joys[k], &ctx);
            }
            let stats: Vec<&str> = rec["stats"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_str().unwrap())
                .collect();
            assert_eq!(out.stats_lines, stats, "{ctx}");
            match (&out.debug_stats, rec["json"].as_str()) {
                (None, None) => {}
                (Some(a), Some(b)) => {
                    let (a, b): (Value, Value) = (
                        serde_json::from_str(a).unwrap(),
                        serde_json::from_str(b).unwrap(),
                    );
                    assert_eq!(a, b, "{ctx}");
                }
                other => panic!("{ctx}: {other:?}"),
            }
            assert_eq!(n.connected(), rec["connected"].as_bool().unwrap(), "{ctx}");
            assert_eq!(
                n.buffered() as u64,
                rec["buf"].as_u64().unwrap(),
                "{ctx}: buffer"
            );
            total += 1;
        }
    }
    println!("elrs: {total} ticks, {published} joy messages");
    for row in f["crc"].as_array().unwrap() {
        let d: Vec<u8> = row[0]
            .as_array()
            .unwrap()
            .iter()
            .map(|b| b.as_u64().unwrap() as u8)
            .collect();
        assert_eq!(u64::from(crsf_crc8(&d)), row[1].as_u64().unwrap());
    }
}

#[test]
fn bad_layout_is_an_error_not_a_panic() {
    let p = ElrsParams {
        axes_joy_indices: vec![99, 3],
        ..ElrsParams::default()
    };
    assert!(matches!(
        ElrsJoy::new(p, 0.0),
        Err(ElrsError::Layout { .. })
    ));
}

#[test]
fn arbitrary_bytes_never_panic_and_serial_error_resets() {
    let mut n = ElrsJoy::new(ElrsParams::default(), 0.0).unwrap();
    let mut x: u32 = 12345;
    for t in 0..3000 {
        let mut chunk = Vec::new();
        for _ in 0..(t % 97) {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            chunk.push((x >> 24) as u8);
        }
        n.spin_once(&chunk, t as f64 * 0.01);
        assert!(n.buffered() <= 70, "parser keeps at most one partial frame");
    }
    n.on_serial_error();
    assert!(!n.connected());
    assert_eq!(n.buffered(), 0);
}
