//! keyboard_joy, imu_mount_calibration, carto_metrics, finish_map and global_velocity_planner.

mod common;
use common::*;
use std::cell::RefCell;
use unicorn_tools::stack_master::carto_metrics::*;
use unicorn_tools::stack_master::finish_map::*;
use unicorn_tools::stack_master::global_velocity_planner::*;
use unicorn_tools::stack_master::imu_mount_calibration::*;
use unicorn_tools::stack_master::keyboard_joy::*;
use unicorn_tools::stack_master::simple_mux::MuxFlavor;

fn key_of(name: &str) -> Key {
    match name {
        "up" => Key::Up,
        "down" => Key::Down,
        "left" => Key::Left,
        "right" => Key::Right,
        "space" => Key::Space,
        "shift" => Key::Other,
        c => Key::Char(c.chars().next().unwrap()),
    }
}

#[test]
fn keyboard_matches_both_originals() {
    let f = fixture("keyboard");
    let mut ticks = 0;
    for case in f.as_array().unwrap() {
        let flavor = if case["flavor"] == "unicorn" {
            MuxFlavor::Unicorn
        } else {
            MuxFlavor::CreatingAutonomousCar
        };
        let mut k = KeyboardJoy::new(flavor);
        let exp = case["expected"].as_array().unwrap();
        let mut e = 0;
        for op in case["ops"].as_array().unwrap() {
            match op[0].as_str().unwrap() {
                "press" => k.on_press(key_of(op[1].as_str().unwrap())),
                "release" => k.on_release(key_of(op[1].as_str().unwrap())),
                _ => {
                    let m = k.step();
                    assert_eq!(m.axes.to_vec(), nums(&exp[e][0]));
                    assert_eq!(m.buttons.to_vec(), ints(&exp[e][1]));
                    e += 1;
                    ticks += 1;
                }
            }
        }
        assert_eq!(k.quit_requested(), case["quit"].as_bool().unwrap());
    }
    println!("keyboard: {ticks} ticks");
}

#[test]
fn imu_mount_matches_the_original() {
    let f = fixture("misc");
    let cfg_yaw = yaw_from_config(f["yaw_cfg"].as_str().unwrap())
        .unwrap()
        .unwrap();
    assert_close(cfg_yaw, num(&f["yaw_from_cfg"]), 0.0, "config yaw");
    for case in f["imu"].as_array().unwrap() {
        let mut c = ImuMountCalibration::new(2.0);
        let samples = case["samples"].as_array().unwrap();
        let stamps = case["stamps"].as_array();
        let mut fired = None;
        for (i, s) in samples.iter().enumerate() {
            let t = stamps.map_or(i as i64 * 10_000_000, |st| st[i].as_i64().unwrap());
            let a = nums(s);
            if c.on_imu(1_000_000_000 + t, [a[0], a[1], a[2]]) {
                fired = Some(i);
                break;
            }
        }
        assert_eq!(
            fired.map(|v| v as i64),
            case["fired"].as_i64(),
            "{}",
            case["name"]
        );
        if fired.is_none() {
            continue;
        }
        let yaw_param = num(&case["yaw"]);
        let (yaw, src) = if yaw_param.is_nan() {
            (cfg_yaw, YawSource::Config("cfg".into()))
        } else {
            (yaw_param, YawSource::Parameter)
        };
        let r = c.finish(yaw, src);
        assert_eq!(
            r.yaml_block,
            case["printed"].as_str().unwrap(),
            "{}",
            case["name"]
        );
        // The sanity property the original logs: the result maps gravity onto +z.
        assert!(
            (r.check_up[2] - 1.0).abs() < 1e-9 && r.check_up[0].abs() < 1e-9,
            "{:?}",
            r.check_up
        );
    }
}

#[test]
fn carto_text_matches_the_original() {
    let f = fixture("misc");
    for (name, case) in f["carto"].as_object().unwrap() {
        let fams: Vec<MetricFamily> = case["families"]
            .as_array()
            .unwrap()
            .iter()
            .map(|fam| MetricFamily {
                name: fam["name"].as_str().unwrap().into(),
                metrics: fam["metrics"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|m| Metric {
                        labels: m["labels"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|l| {
                                (
                                    l[0].as_str().unwrap().to_string(),
                                    l[1].as_str().unwrap().to_string(),
                                )
                            })
                            .collect(),
                        value: num(&m["value"]),
                        counts_by_bucket: m["buckets"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|b| Bucket {
                                bucket_boundary: num(&b[0]),
                                count: num(&b[1]),
                            })
                            .collect(),
                    })
                    .collect(),
            })
            .collect();
        assert_eq!(
            snapshot_text(&fams, "12:34:56"),
            case["text"].as_str().unwrap(),
            "{name}"
        );
    }
}

#[test]
fn finish_map_plans_match_both_originals() {
    let f = fixture("misc");
    let maps_dir = f["maps_dir"].as_str().unwrap();
    for run in f["finish_runs"].as_array().unwrap() {
        let flavor = if run["flavor"] == "unicorn" {
            MuxFlavor::Unicorn
        } else {
            MuxFlavor::CreatingAutonomousCar
        };
        let existing: Vec<&str> = run["existing"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap())
            .collect();
        let ids = ints(&run["ids"]);
        assert_eq!(
            trajectory_to_finish(flavor, &ids),
            run["finished"][0].as_i64().unwrap() as i32,
            "{run}"
        );
        let base = map_basename(flavor, "m", |n| existing.contains(&n));
        assert_eq!(
            format!("{maps_dir}/{base}.pbstream"),
            run["written"][0][0].as_str().unwrap(),
            "{run}"
        );
        assert!(run["written"][0][1].as_bool().unwrap());

        let (render, timeout) = render_command(flavor, maps_dir, &base, 0.05);
        let exp: Vec<&str> = run["cmds"][0]["cmd"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap())
            .collect();
        assert_eq!(render, exp, "{run}");
        assert_eq!(timeout, run["cmds"][0]["timeout"].as_u64().unwrap());

        let (body, cwd, t2) = rebuild_command(flavor, maps_dir);
        assert_eq!(run["cmds"][1]["cmd"][2].as_str().unwrap(), body, "{run}");
        assert_eq!(
            run["cmds"][1]["cwd"].as_str().unwrap(),
            cwd.to_string_lossy()
        );
        assert_eq!(run["cmds"][1]["timeout"].as_u64().unwrap(), t2);
    }
    assert_eq!(
        fix_yaml_image_path(f["yaml_fix"][0].as_str().unwrap(), "m.png"),
        f["yaml_fix"][1].as_str().unwrap()
    );
}

/// `(ihdr, decoded scanlines)` from our PNG bytes.
fn parse_png(png: &[u8]) -> (Vec<u8>, Vec<u8>) {
    use std::io::Read;
    assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
    let (mut pos, mut ihdr, mut raw) = (8, Vec::new(), Vec::new());
    while pos < png.len() {
        let len = u32::from_be_bytes(png[pos..pos + 4].try_into().unwrap()) as usize;
        let tag = &png[pos + 4..pos + 8];
        let body = &png[pos + 8..pos + 8 + len];
        if tag == b"IHDR" {
            ihdr = body.to_vec();
        } else if tag == b"IDAT" {
            flate2::read::ZlibDecoder::new(body)
                .read_to_end(&mut raw)
                .unwrap();
        }
        pos += 12 + len;
    }
    (ihdr, raw)
}

fn crc(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

#[test]
fn pgm_conversion_matches_the_original() {
    let f = fixture("misc");
    for case in f["pgm"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let data: Vec<u8> = if name == "real_f" {
            std::fs::read(map_file("f.pgm")).unwrap()
        } else {
            case["data"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_u64().unwrap() as u8)
                .collect()
        };
        let res = pgm_to_png(&data);
        if !case["ok"].as_bool().unwrap() {
            assert!(res.is_err(), "{name} should fail");
            continue;
        }
        let png = res.unwrap_or_else(|e| panic!("{name}: {e}"));
        let (ihdr, raw) = parse_png(&png);
        assert_eq!(
            ihdr,
            case["ihdr"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_u64().unwrap() as u8)
                .collect::<Vec<_>>(),
            "{name}"
        );
        assert_eq!(
            raw.len() as u64,
            case["raw_len"].as_u64().unwrap(),
            "{name}"
        );
        assert_eq!(
            u64::from(crc(&raw)),
            case["raw_crc"].as_u64().unwrap(),
            "{name}"
        );
        if name == "real_f" {
            // An independent decoder agrees, on the real map.
            let img = image::load_from_memory(&png).unwrap().into_luma8();
            let text_end = data.len() - (img.width() * img.height()) as usize;
            assert_eq!(img.as_raw().as_slice(), &data[text_end..]);
            println!(
                "f.pgm: {} bytes -> ours {} bytes, python {}",
                data.len(),
                png.len(),
                case["png_len"]
            );
        }
    }
}

type Seen = (f64, f64, f64, usize, bool);

struct FixtureProfile<'a> {
    vx: Vec<f64>,
    seen: RefCell<Option<Seen>>,
    expect_ggv: &'a serde_json::Value,
}

impl VelProfilePlanner for FixtureProfile<'_> {
    fn calc_vel_profile(&self, input: &VelProfileInput<'_>) -> Result<Vec<f64>, String> {
        assert_eq!(input.ggv.len(), self.expect_ggv.as_array().unwrap().len());
        *self.seen.borrow_mut() = Some((
            input.v_max,
            input.drag_coeff,
            input.m_veh,
            input.kappa.len(),
            input.closed,
        ));
        assert!(input.el_lengths.iter().all(|&e| e == 0.1));
        Ok(self.vx.clone())
    }
}

#[test]
fn velocity_planner_shell_matches_the_original() {
    let f = fixture("misc");
    let wp = iqp();
    for (ver, case) in f["planner"].as_object().unwrap() {
        let dir = stack_root().join("stack_master/config").join(ver);
        let p = VelocityPlanner::from_config_dir(&dir).unwrap();
        let table =
            |v: &serde_json::Value| v.as_array().unwrap().iter().map(nums).collect::<Vec<_>>();
        assert_eq!(p.ggv, table(&case["ggv"]), "{ver} ggv");
        assert_eq!(p.ax_max_machines, table(&case["ax"]), "{ver} ax");
        assert_eq!(p.b_ax_max_machines, table(&case["bx"]), "{ver} bx");
        assert_eq!(p.dyn_model_exp, num(&case["exp"]));
        assert_eq!(p.filt_window, case["filt"].as_i64());
        for (name, content) in p.csv_files() {
            assert_eq!(
                content,
                case["csvs"][name].as_str().unwrap(),
                "{ver} {name}"
            );
        }
        let seam = FixtureProfile {
            vx: nums(&case["vx"]),
            seen: RefCell::new(None),
            expect_ggv: &case["ggv"],
        };
        let mut w = wp.clone();
        p.on_waypoints(&mut w, &seam).unwrap();
        let seen = seam.seen.borrow().unwrap();
        assert_eq!(
            seen,
            (
                num(&case["v_max"]),
                num(&case["drag"]),
                num(&case["mass"]),
                case["n"].as_u64().unwrap() as usize,
                case["closed"].as_bool().unwrap()
            )
        );
        let ax: Vec<f64> = w.iter().map(|x| x.ax_mps2).collect();
        assert_eq!(ax, nums(&case["ax_out"]), "{ver} ax_mps2");
        let vx: Vec<f64> = w.iter().map(|x| x.vx_mps).collect();
        assert_eq!(vx, nums(&case["vx"]));
    }
}
