//! system_identification: steering lookup tables and excitation profiles.

mod common;
use common::*;
use serde_json::Value;
use unicorn_tools::system_identification::id_controller::*;
use unicorn_tools::system_identification::steering_lookup::*;

fn cfg(name: &str) -> std::path::PathBuf {
    stack_root()
        .join("TODO/system_identification/steering_lookup/cfg")
        .join(name)
}

#[test]
fn lookups_match_the_original_on_real_tables() {
    let f = fixture("sysid");
    for t in f["tables"].as_array().unwrap() {
        let table = LookupSteerAngle::from_csv(
            &std::fs::read_to_string(cfg(t["file"].as_str().unwrap())).unwrap(),
        )
        .unwrap();
        for c in t["cases"].as_array().unwrap() {
            assert_close(
                table.lookup(num(&c[0]), num(&c[1])),
                num(&c[2]),
                1e-13,
                &format!("{c}"),
            );
        }
    }
    for t in f["npy"].as_array().unwrap() {
        let table = LookupSteerAngleLongAcc::from_npy(
            &std::fs::read(cfg(t["file"].as_str().unwrap())).unwrap(),
        )
        .unwrap();
        for c in t["cases"].as_array().unwrap() {
            assert_close(
                table.lookup(num(&c[0]), num(&c[1]), num(&c[2])),
                num(&c[3]),
                1e-13,
                &format!("{c}"),
            );
        }
    }
    for row in f["pure"].as_array().unwrap() {
        let (c, ci, s, si) = find_closest_neighbors(&nums(&row[0]), num(&row[1])).unwrap();
        let e = nums(&row[2]);
        assert_eq!(
            [c, ci as f64, s, si as f64],
            [e[0], e[1], e[2], e[3]],
            "{row}"
        );
    }
    assert!(LookupSteerAngle::from_csv("").is_err());
    assert!(LookupSteerAngleLongAcc::from_npy(b"nope").is_err());
}

fn params(v: &Value) -> IdParams {
    let mut p = IdParams::default();
    if let Some(e) = v.get("experiment") {
        p.experiment = e.as_i64().unwrap();
    }
    if let Some(e) = v.get("acc_profile") {
        p.acc_profile = e.as_i64().unwrap();
    }
    p
}

#[test]
fn id_controller_matches_the_original() {
    let f = fixture("sysid");
    for run in f["runs"].as_array().unwrap() {
        let p = params(&run["params"]);
        for row in run["trace"].as_array().unwrap() {
            let t = num(&row[0]);
            let exp = &row[1];
            let cmds = step(&p, t);
            let list = |key: &str| -> Vec<f64> { exp.get(key).map_or_else(Vec::new, nums) };
            let pick =
                |f: fn(&IdCommand) -> Option<f64>| cmds.iter().filter_map(f).collect::<Vec<f64>>();
            let ctx = format!("{} t={t}", run["params"]);
            assert_eq!(
                pick(|c| if let IdCommand::Erpm(v) = c {
                    Some(*v)
                } else {
                    None
                }),
                list("/vesc/commands/motor/speed"),
                "{ctx}"
            );
            assert_eq!(
                pick(|c| if let IdCommand::Current(v) = c {
                    Some(*v)
                } else {
                    None
                }),
                list("/vesc/commands/motor/current"),
                "{ctx}"
            );
            assert_eq!(
                pick(|c| if let IdCommand::Brake(v) = c {
                    Some(*v)
                } else {
                    None
                }),
                list("/vesc/commands/motor/brake"),
                "{ctx}"
            );
            let servo = pick(|c| {
                if let IdCommand::Servo(v) = c {
                    Some(*v)
                } else {
                    None
                }
            });
            max_err(&servo, &list("/vesc/commands/servo/position"), 1e-15, &ctx);
            let drives: Vec<[f64; 4]> = cmds
                .iter()
                .filter_map(|c| {
                    if let IdCommand::Drive {
                        steering_angle,
                        speed,
                        acceleration,
                        jerk,
                    } = c
                    {
                        Some([*steering_angle, *speed, *acceleration, *jerk])
                    } else {
                        None
                    }
                })
                .collect();
            let want: Vec<Vec<f64>> = exp.get("drive").map_or_else(Vec::new, |d| {
                d.as_array().unwrap().iter().map(nums).collect()
            });
            assert_eq!(drives.len(), want.len(), "{ctx}");
            for (a, b) in drives.iter().zip(&want) {
                max_err(a, b, 1e-15, &ctx);
            }
        }
    }
}
