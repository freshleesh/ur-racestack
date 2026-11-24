//! Sector scaling, overtaking interpolation and the slicers' computation, on map `f`.

mod common;
use common::*;
use serde_json::{Map, Value};
use unicorn_core::{FrenetConverter, Wpnt};
use unicorn_tools::overtaking_sector_tuner::*;
use unicorn_tools::sector_tuner::*;

fn sector_params(flat: &Map<String, Value>) -> SectorParams {
    let n = flat["n_sectors"].as_u64().unwrap() as usize;
    let sectors = (0..n)
        .map(|i| Sector {
            start: flat[&format!("Sector{i}.start")].as_i64().unwrap(),
            end: flat[&format!("Sector{i}.end")].as_i64().unwrap(),
            scaling: num(&flat[&format!("Sector{i}.scaling")]),
            only_ftg: flat[&format!("Sector{i}.only_FTG")].as_bool().unwrap(),
            no_ftg: flat[&format!("Sector{i}.no_FTG")].as_bool().unwrap(),
        })
        .collect();
    SectorParams {
        global_limit: num(&flat["global_limit"]),
        n_sectors: n,
        sectors,
        save_params: false,
        save_yaml_path: String::new(),
    }
}

#[test]
fn map_yaml_loads_like_the_generator_read_it() {
    let p = SectorParams::load(map_file("speed_scaling.yaml")).unwrap();
    assert_eq!(
        p,
        sector_params(fixture("sectors")["tables"]["real"].as_object().unwrap())
    );
    let o = OtParams::load(map_file("ot_sectors.yaml")).unwrap();
    assert_eq!((o.n_sectors, o.spline_len, o.yeet_factor), (2, 30, 1.25));
}

#[test]
fn velocity_scaling_matches_the_original() {
    let f = fixture("sectors");
    for (name, table) in f["tables"].as_object().unwrap() {
        let t = SectorTuner::new(sector_params(table.as_object().unwrap()));
        for (s, e) in f["scalings"][name].as_array().unwrap().iter().enumerate() {
            match t.get_vel_scaling(s) {
                Ok(v) => assert_close(v, num(e), 0.0, &format!("{name}[{s}]")),
                Err(_) => assert!(e.is_null(), "{name}[{s}]: expected {e}"),
            }
        }
    }
}

#[test]
fn node_sequences_match_including_the_aliasing_of_the_first_message() {
    let f = fixture("sectors");
    let wp = iqp();
    let short: Vec<Wpnt> = wp[..wp.len() - 100].to_vec();
    for (name, seq) in f["seqs"].as_object().unwrap() {
        let mut t = SectorTuner::new(sector_params(f["three"].as_object().unwrap()));
        let exp = seq["expected"].as_array().unwrap();
        let mut e = 0;
        for op in seq["ops"].as_array().unwrap() {
            match op.as_str().unwrap() {
                "wp" => t.on_global_waypoints(wp.clone()),
                "wp_short" => t.on_global_waypoints(short.clone()),
                "update" => t.on_update_map(),
                _ => {
                    match t.step() {
                        Ok(Some(out)) => {
                            let vx: Vec<f64> = out.iter().map(|w| w.vx_mps).collect();
                            max_err(&vx, &nums(&exp[e]), 0.0, &format!("{name} tick {e}"));
                        }
                        Ok(None) => panic!("{name}: no output"),
                        Err(err) => assert_eq!(exp[e], "IndexError", "{name} tick {e}: {err}"),
                    }
                    e += 1;
                }
            }
        }
        assert_eq!(e, exp.len());
    }
}

#[test]
fn saving_and_slicing_produce_the_same_bytes() {
    let f = fixture("sectors");
    let mut raw = sector_params(f["three"].as_object().unwrap());
    let mut t = SectorTuner::new(raw.clone());
    raw.save_params = true;
    raw.save_yaml_path = "x.yaml".into();
    assert_eq!(t.on_params(raw).unwrap(), f["saved"].as_str().unwrap());
    for (i, k) in ["a", "b", "c"].iter().enumerate() {
        assert_close(
            t.params().sectors[i].scaling,
            num(&f["clipped_after_save"][k]),
            0.0,
            "clip after save",
        );
    }

    let drive = |case: &Value| {
        let mut st = SlicerState::default();
        for op in case["script"].as_array().unwrap() {
            match op.as_str() {
                Some("select") => st.select(),
                Some("done") => st.finish(case["n_wpnts"].as_u64().unwrap() as usize),
                _ => st.update_slider(num(op)),
            }
        }
        st
    };
    for case in f["slicer"].as_array().unwrap() {
        let mut st = drive(case);
        let text = slicer_yaml(&mut st, case["n_wpnts"].as_u64().unwrap() as usize);
        assert_eq!(text, case["text"].as_str().unwrap(), "{}", case["script"]);
        assert_eq!(
            st.sector_pnts,
            case["pnts"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_i64().unwrap())
                .collect::<Vec<_>>()
        );
    }
    for case in f["ot_slicer"].as_array().unwrap() {
        let mut st = drive(case);
        let text = ot_slicer_yaml(&mut st, case["n_wpnts"].as_u64().unwrap() as usize);
        assert_eq!(text, case["text"].as_str().unwrap(), "{}", case["script"]);
    }
}

fn ot_params(flat: &Map<String, Value>) -> OtParams {
    let n = flat["n_sectors"].as_u64().unwrap() as usize;
    OtParams {
        n_sectors: n,
        yeet_factor: num(&flat["yeet_factor"]),
        spline_len: num(&flat["spline_len"]) as i64,
        ot_sector_begin: num(&flat["ot_sector_begin"]),
        sectors: (0..n)
            .map(|i| OtSector {
                start: flat[&format!("Overtaking_sector{i}.start")]
                    .as_i64()
                    .unwrap(),
                end: flat[&format!("Overtaking_sector{i}.end")].as_i64().unwrap(),
                ot_flag: flat[&format!("Overtaking_sector{i}.ot_flag")]
                    .as_bool()
                    .unwrap(),
            })
            .collect(),
        save_params: false,
        save_yaml_path: String::new(),
    }
}

#[test]
fn overtaking_line_matches_the_original_on_map_f() {
    let f = fixture("ot");
    let m = map_waypoints();
    let conv = {
        let x: Vec<f64> = m.iqp.iter().map(|w| w.x_m).collect();
        let y: Vec<f64> = m.iqp.iter().map(|w| w.y_m).collect();
        let psi: Vec<f64> = m.iqp.iter().map(|w| w.psi_rad).collect();
        FrenetConverter::new(&x, &y, Some(&psi)).unwrap()
    };
    let (mut worst_blend, mut worst_final, mut worst_kappa, mut worst_sd) =
        (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    for (name, case) in f["variants"].as_object().unwrap() {
        let p = ot_params(case["params"].as_object().unwrap());
        let sched = interpolating_schedule(&p, m.iqp.len());
        if case.get("error").is_some() {
            assert!(
                matches!(sched, Err(OtError::ScheduleIndex { .. })),
                "{name}: {sched:?}"
            );
            continue;
        }
        let sched = sched.unwrap();
        max_err(
            &sched,
            &nums(&case["schedule"]),
            1e-15,
            &format!("{name} schedule"),
        );

        let mut node = OvertakingInterpolator::new(p);
        node.on_global_waypoints(m.iqp.clone());
        node.on_scaled(m.iqp.clone()).unwrap();
        node.on_shortest_path(m.shortest_path.clone()).unwrap();
        let blended = node.interpolate_line(&sched).unwrap();
        let exp = case["blended"].as_array().unwrap();
        assert_eq!(blended.len(), exp.len());
        for (w, e) in blended.iter().zip(exp) {
            worst_blend = worst_blend
                .max((w.x_m - num(&e[0])).abs())
                .max((w.y_m - num(&e[1])).abs());
            assert_close(w.vx_mps, num(&e[2]), 1e-12, "blended vx");
        }

        let out = recalculate_ot_s(&blended, &conv).unwrap();
        let exp = case["final"].as_array().unwrap();
        assert_eq!(out.len(), exp.len(), "{name}: resampled length");
        for (w, e) in out.iter().zip(exp) {
            assert_eq!(i64::from(w.id), e[0].as_i64().unwrap());
            worst_final = worst_final
                .max((w.x_m - num(&e[1])).abs())
                .max((w.y_m - num(&e[2])).abs())
                .max((w.vx_mps - num(&e[3])).abs());
            worst_kappa = worst_kappa.max((w.kappa_radpm - num(&e[4])).abs());
            worst_sd = worst_sd
                .max((w.s_m - num(&e[5])).abs())
                .max((w.d_m - num(&e[6])).abs());
            assert_eq!(
                (w.psi_rad, w.ax_mps2, w.d_left, w.d_right),
                (0.0, 0.0, 0.0, 0.0)
            );
        }
    }
    println!("OT worst differences: blended xy {worst_blend:e}, resampled xyv {worst_final:e}, kappa {worst_kappa:e}, s/d {worst_sd:e}");
    assert!(worst_blend < 1e-8 && worst_final < 1e-8 && worst_kappa < 1e-5 && worst_sd < 1e-7);
}

#[test]
fn overtaking_node_flow_matches_the_original() {
    let f = fixture("ot");
    let m = map_waypoints();
    let mut n = OvertakingInterpolator::new(ot_params(
        f["variants"]["first"]["params"].as_object().unwrap(),
    ));
    let flow = f["flow"].as_array().unwrap();
    // Nothing yet.
    assert!(n.step().unwrap().is_none());
    assert_eq!(flow[0][1], false);
    n.on_global_waypoints(m.iqp.clone());
    n.on_scaled(m.iqp.clone()).unwrap();
    n.on_shortest_path(m.shortest_path.clone()).unwrap();
    // The tick that builds the converter publishes nothing.
    assert!(n.step().unwrap().is_none());
    assert_eq!(flow[1][2], 0);
    let len = n.step().unwrap().unwrap().len();
    assert_eq!(len as u64, flow[2][2].as_u64().unwrap());
    // A speed-sector event keeps publishing the old line until a new scaled line arrives.
    n.on_speed_sector_params_changed();
    assert_eq!(n.step().unwrap().unwrap().len(), len);
    assert_eq!(flow[3][2], true);
    n.on_scaled(m.iqp.clone()).unwrap();
    assert!(n.step().unwrap().is_some());
    assert_eq!(flow[4][2], false);

    let mut p = ot_params(f["variants"]["three"]["params"].as_object().unwrap());
    let mut node = OvertakingInterpolator::new(p.clone());
    p.save_params = true;
    p.save_yaml_path = "o.yaml".into();
    assert_eq!(node.on_params(p).unwrap(), f["saved"].as_str().unwrap());
}

#[test]
fn bad_inputs_are_errors_not_panics() {
    let wp = iqp();
    let mut n = OvertakingInterpolator::new(OtParams::load(map_file("ot_sectors.yaml")).unwrap());
    assert!(n.on_scaled(wp[..2].to_vec()).is_err());
    let mut rev = wp.clone();
    rev.reverse();
    assert!(n.on_shortest_path(rev).is_err());
    assert!(
        SectorParams::from_yaml("speed_sector_tuner: {ros__parameters: {n_sectors: 3}}").is_err()
    );
    assert!(SectorParams::from_yaml(": : :").is_err());
    let p = OtParams {
        n_sectors: 5,
        sectors: vec![],
        ..OtParams::load(map_file("ot_sectors.yaml")).unwrap()
    };
    assert!(interpolating_schedule(&p, 10).is_err());
    // A later parameter table with fewer sectors than n_sectors must not index out of bounds.
    let mut t = SectorTuner::new(SectorParams::load(map_file("speed_scaling.yaml")).unwrap());
    let mut raw = t.params().clone();
    raw.sectors.clear();
    assert!(t.on_params(raw).is_none());
    assert!(t.get_vel_scaling(0).is_err());
}
