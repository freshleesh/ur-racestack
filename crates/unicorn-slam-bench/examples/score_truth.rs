//! Debug: mean map probability of scan endpoints at the true pose (and perturbed poses).
use unicorn_slam::io::rosmap::load_ros_map;
use unicorn_slam::Pose2;
use unicorn_slam_bench::dataset::{interpolate, Dataset};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let d = Dataset::load(std::path::Path::new(&a[1])).unwrap();
    let g = load_ros_map(std::path::Path::new(&a[2]), 0.05).unwrap();
    for s in d.scans.iter().step_by(300) {
        let base = interpolate(&d.truth, s.time).unwrap();
        let lp = base.compose(&d.laser_to_base());
        let pts = s.timed_points();
        for (name, off) in [
            ("truth", Pose2::IDENTITY),
            ("+0.5x", Pose2::new(0.5, 0.0, 0.0)),
            ("+10deg", Pose2::new(0.0, 0.0, 0.17)),
        ] {
            let p = lp.compose(&off);
            let sc: f32 = pts
                .iter()
                .map(|q| g.probability(g.limits().cell_index(p.apply_f32(q.p))))
                .sum::<f32>()
                / pts.len() as f32;
            print!("{name} {sc:.3}  ");
        }
        println!("t={:.1}", s.time);
    }
}
