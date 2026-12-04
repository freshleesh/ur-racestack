//! Debug: run the planner on frames dumped from a bag (JSON: wpnts = raceline, frames = [{x, y, yaw, v, pts: [[x, y]]}]).
//! Prints the path at 1, 2, 3 m and where the A* path or the corridor changed since the last frame.
//!     cargo run -p unicorn-astar --example replay_dump -- <dump.json>
use unicorn_astar::{Params, Planner, Track};
use unicorn_core::wpnt::Wpnt;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let wpnts: Vec<Wpnt> = serde_json::from_value(v["wpnts"].clone()).unwrap();
    let track = Track::new(&wpnts).unwrap();
    let mut pl = Planner::new(Params::default());
    let mut seed = None;
    let mut last: Option<Vec<(f64, f64, f64)>> = None;
    for (n, f) in v["frames"].as_array().unwrap().iter().enumerate() {
        let (x, y, sp) = (f["x"].as_f64().unwrap(), f["y"].as_f64().unwrap(), f["v"].as_f64().unwrap());
        let yaw = f["yaw"].as_f64();
        let (cs, cd) = match seed { Some(s) => track.frenet_seeded(x, y, s), None => track.frenet(x, y) };
        seed = Some(cs);
        let pts: Vec<(f64, f64)> = f["pts"].as_array().unwrap().iter()
            .map(|q| track.frenet(q[0].as_f64().unwrap(), q[1].as_f64().unwrap())).collect();
        let plan = pl.plan_from(&track, cs, cd, yaw, sp, &pts);
        let at = |k: usize| plan.wpnts.get(k).map_or(f64::NAN, |w| w.d_m);
        let mut diff = String::new();
        if let Some(l) = &last {
            for (i, (c, p)) in plan.corridor.iter().zip(l).enumerate().take(40) {
                if (c.0 - p.0).abs() > 1e-6 || (c.1 - p.1).abs() > 1e-6 || (c.2 - p.2).abs() > 1e-6 {
                    diff += &format!(" [{i}: A* {:+.2}->{:+.2} lo {:+.2}->{:+.2} hi {:+.2}->{:+.2}]", p.0, c.0, p.1, c.1, p.2, c.2);
                }
            }
        }
        println!("frame {n:3} s {cs:.3} d {cd:+.4} | d@1,2,3 m {:+.3} {:+.3} {:+.3} |{}", at(10), at(20), at(30), if diff.len() > 400 { &diff[..400] } else { &diff });
        last = Some(plan.corridor.clone());
    }
}
