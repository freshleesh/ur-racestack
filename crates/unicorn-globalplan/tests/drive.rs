//! Can the car drive the Rust-generated raceline? Generates `global_waypoints.json` for each map, puts it
//! in a scratch stack root next to the map and controller config, and runs `unicorn_stack::timetrial`.

use std::path::{Path, PathBuf};
use unicorn_globalplan::{GlobalPlanner, PlannerParams};
use unicorn_stack::timetrial::{run, Options, Summary};

fn stack() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack")
}

fn scratch_root(map: &str, tag: &str) -> PathBuf {
    let root = std::env::temp_dir().join(format!(
        "globalplan_drive_{tag}_{map}_{}",
        std::process::id()
    ));
    let maps = root.join("stack_master/maps").join(map);
    std::fs::create_dir_all(&maps).unwrap();
    std::fs::create_dir_all(root.join("stack_master/config")).unwrap();
    let src = stack().join("stack_master");
    for ext in ["yaml", "png"] {
        std::fs::copy(
            src.join("maps").join(map).join(format!("{map}.{ext}")),
            maps.join(format!("{map}.{ext}")),
        )
        .unwrap();
    }
    std::fs::copy(
        src.join("config/controller.yaml"),
        root.join("stack_master/config/controller.yaml"),
    )
    .unwrap();
    root
}

fn time_trial(root: &Path, map: &str, duration: f64) -> Summary {
    let opts = Options {
        stack_root: root.to_path_buf(),
        map: map.to_string(),
        duration,
        speed_scale: 1.0,
        noise: false,
        record_trace: false,
    };
    run(&opts).unwrap().0
}

fn drive(map: &str) {
    let src = stack().join("stack_master");
    let root = scratch_root(map, "rust");
    let map_dir = src.join("maps").join(map);
    let yaml = std::fs::read_to_string(src.join("config/global_planner_params.yaml")).unwrap();
    let p = PlannerParams::from_ros_yaml(&yaml)
        .unwrap()
        .for_raceline_generator(map, &map_dir, false, false);
    let input = src.join("config").join(&p.racecar_version);
    let mut planner = GlobalPlanner::new(p, &input, &map_dir).unwrap();
    let r = planner.global_plan_loop().unwrap();
    r.file
        .write(
            &root
                .join("stack_master/maps")
                .join(map)
                .join("global_waypoints.json"),
        )
        .unwrap();
    let rust = time_trial(&root, map, 60.0);
    println!(
        "{map} Rust line, estimated lap {:.3} s: {}",
        r.est_lap_time_iqp,
        serde_json::to_string(&rust).unwrap()
    );

    // Same trial on the file committed in the stack, to have something to set it against.
    let committed = time_trial(&stack(), map, 60.0);
    println!(
        "{map} committed line: {}",
        serde_json::to_string(&committed).unwrap()
    );
    std::fs::remove_dir_all(&root).ok();

    let doc = serde_json::to_value(&rust).unwrap();
    assert!(
        doc["collided_at"].is_null(),
        "car crashed on the Rust line: {doc}"
    );
    let laps = doc["laps"].as_array().unwrap();
    assert!(laps.len() >= 2, "expected at least two laps in 60 s: {doc}");
}

#[test]
fn car_drives_rust_line_on_f() {
    drive("f");
}

#[test]
fn car_drives_rust_line_on_map_test() {
    drive("map_test");
}
