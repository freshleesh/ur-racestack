//! Turns a saved map into `global_waypoints.json`: `raceline_generator.launch.xml` without ROS.

use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;
use unicorn_globalplan::{GlobalPlanner, PlannerParams};

const USAGE: &str = "\
usage: unicorn-globalplan --stack-root DIR --map NAME --output FILE [options]

  --stack-root DIR   stack data folder (maps and config; default stack/ of this repository)
  --map NAME         map folder in stack_master/maps
  --output FILE      where to write global_waypoints.json. Required: the map's own file is never
                     overwritten unless you name it here
  --map-dir DIR      read <NAME>.yaml and <NAME>.png from DIR instead of stack_master/maps/NAME
  --params FILE      planner parameters (default: stack_master/config/global_planner_params.yaml)
  --sim              use config/SIM rather than config/CAR, like the launch argument sim:=true
  --reverse          reverse the raceline direction, like reverse:=true
  --timing FILE      write stage timings as JSON
";

fn run() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let (mut root, mut map, mut output, mut map_dir, mut params_path, mut timing) =
        (None, None, None, None, None, None);
    let (mut sim, mut reverse) = (false, false);
    while let Some(a) = args.next() {
        let mut value = |name: &str| {
            args.next()
                .ok_or_else(|| format!("{name} needs a value\n{USAGE}"))
        };
        match a.as_str() {
            "--stack-root" => root = Some(PathBuf::from(value("--stack-root")?)),
            "--map" => map = Some(value("--map")?),
            "--output" => output = Some(PathBuf::from(value("--output")?)),
            "--map-dir" => map_dir = Some(PathBuf::from(value("--map-dir")?)),
            "--params" => params_path = Some(PathBuf::from(value("--params")?)),
            "--timing" => timing = Some(PathBuf::from(value("--timing")?)),
            "--sim" => sim = true,
            "--reverse" => reverse = true,
            "-h" | "--help" => {
                print!("{USAGE}");
                return Ok(());
            }
            other => return Err(format!("unknown argument {other}\n{USAGE}")),
        }
    }
    let root: PathBuf = root.ok_or_else(|| format!("--stack-root is required\n{USAGE}"))?;
    let map: String = map.ok_or_else(|| format!("--map is required\n{USAGE}"))?;
    let output: PathBuf = output.ok_or_else(|| format!("--output is required\n{USAGE}"))?;

    let t0 = Instant::now();
    let sm = root.join("stack_master");
    let params_path = params_path.unwrap_or_else(|| sm.join("config/global_planner_params.yaml"));
    let text = std::fs::read_to_string(&params_path)
        .map_err(|e| format!("{}: {e}", params_path.display()))?;
    let map_dir = map_dir.unwrap_or_else(|| sm.join("maps").join(&map));
    let params = PlannerParams::from_ros_yaml(&text)
        .map_err(|e| format!("{}: {e}", params_path.display()))?
        .for_raceline_generator(&map, &map_dir, sim, reverse);
    let input_path = sm.join("config").join(&params.racecar_version);
    let mut planner =
        GlobalPlanner::new(params, &input_path, &map_dir).map_err(|e| e.to_string())?;
    let result = planner.global_plan_loop().map_err(|e| e.to_string())?;
    let t_json = Instant::now();
    result.file.write(&output).map_err(|e| e.to_string())?;
    let json_s = t_json.elapsed().as_secs_f64();
    let total_s = t0.elapsed().as_secs_f64();

    for w in &result.warnings {
        eprintln!("{w}");
    }
    println!("{}", result.file.map_info_str.data);
    println!("wrote {} in {total_s:.3} s", output.display());
    if let Some(path) = timing {
        let iqp_qp_s: f64 = result
            .iqp
            .iqp_iterations
            .iter()
            .chain(&result.iqp_ot.iqp_iterations)
            .map(|i| i.qp_solve_s)
            .sum();
        let parts = |t: &unicorn_globalplan::optimizer::OptimizerTimings| {
            serde_json::json!({"optimization_s": t.optimization_s, "raceline_s": t.raceline_s,
                               "velocity_s": t.velocity_s, "check_s": t.check_s})
        };
        let doc = serde_json::json!({
            "iqp_qp_solve_s": iqp_qp_s,
            "optimizer_iqp": parts(&result.iqp.timings),
            "optimizer_iqp_ot": parts(&result.iqp_ot.timings),
            "optimizer_sp": parts(&result.sp.timings),
            "map": map,
            "process_s": total_s,
            "write_json_s": json_s,
            "stages_s": result.stage_times.0,
            "watershed": result.watershed,
            "iqp_iterations": result.iqp.iqp_iterations.len(),
        });
        std::fs::write(&path, doc.to_string()).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
