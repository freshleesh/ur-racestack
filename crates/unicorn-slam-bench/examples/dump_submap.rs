//! Debug: runs local SLAM for N scans and writes the active submaps as PGM.
//! Usage: dump_submap <data.usds> <n_scans> <out_prefix>
use unicorn_slam::extrapolator::ImuSample;
use unicorn_slam::local::{LocalOptions, LocalTrajectoryBuilder};
use unicorn_slam_bench::dataset::Dataset;
use unicorn_slam_bench::runner::{events, Event, MapImage};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let d = Dataset::load(std::path::Path::new(&a[1])).unwrap();
    let n: usize = a[2].parse().unwrap();
    let mut b = LocalTrajectoryBuilder::new(LocalOptions::stack_mapping(), d.laser_to_base());
    let mut k = 0;
    for (_, _, e) in events(&d) {
        match e {
            Event::Imu(i) => b.add_imu(ImuSample {
                time: d.imu[i].time,
                gyro_z: d.imu[i].gyro_z,
            }),
            Event::Scan(i) => {
                if let Some(r) = b.add_scan(&d.scans[i]) {
                    if k % 40 == 0 {
                        eprintln!(
                            "scan {k} rtcsm {:.3} pose {:?}",
                            r.rtcsm_score, r.local_pose
                        );
                    }
                }
                k += 1;
                if k >= n {
                    break;
                }
            }
            _ => {}
        }
    }
    for (j, s) in b.active_submaps.submaps().iter().enumerate() {
        let m = MapImage::from_grid(&s.grid);
        m.write_pgm(
            std::path::Path::new(&format!("{}_{j}.pgm", a[3])),
            std::path::Path::new(&format!("{}_{j}.yaml", a[3])),
        )
        .unwrap();
    }
}
