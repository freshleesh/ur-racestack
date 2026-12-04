//! Debug: run the planner on frames dumped from a bag (JSON: wpnts = raceline, frames = [{x, y, v, pts: [[x, y]]}]).
//!     cargo run -p unicorn-astar --example replay_dump -- <dump.json> [w_prev]
use unicorn_astar::{Params, Planner, Track};
use unicorn_core::wpnt::Wpnt;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let wpnts: Vec<Wpnt> = serde_json::from_value(v["wpnts"].clone()).unwrap();
    let track = Track::new(&wpnts).unwrap();
    let mut p = Params::default();
    if let Some(w) = a.get(2) { p.w_prev = w.parse().unwrap(); }
    let mut pl = Planner::new(p);
    let mut seed = None;
    for (n, f) in v["frames"].as_array().unwrap().iter().enumerate() {
        let (x, y, sp) = (f["x"].as_f64().unwrap(), f["y"].as_f64().unwrap(), f["v"].as_f64().unwrap());
        let (cs, cd) = match seed { Some(s) => track.frenet_seeded(x, y, s), None => track.frenet(x, y) };
        seed = Some(cs);
        let t0 = std::time::Instant::now();
        let pts: Vec<(f64, f64)> = f["pts"].as_array().unwrap().iter()
            .map(|q| track.frenet(q[0].as_f64().unwrap(), q[1].as_f64().unwrap())).collect();
        let conv_ms = t0.elapsed().as_secs_f64() * 1e3;
        let plan = pl.plan(&track, cs, cd, sp, &pts);
        let ds: Vec<String> = plan.wpnts.iter().step_by(5).map(|w| format!("{:+.2}", w.d_m)).collect();
        if n % 5 == 0 || n + 1 == v["frames"].as_array().unwrap().len() {
            let (ki, km) = plan.wpnts.iter().enumerate().map(|(i, w)| (i, w.kappa_radpm.abs())).fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
            println!("frame {n:2} s {cs:6.2} d {cd:+.3} cells {:3} off {:.2} |kappa| max {km:.2} at {ki} conv {conv_ms:.2} ms | d: {}", plan.blocked_cells, plan.max_offset, ds.join(" "));
        }
    }
}
