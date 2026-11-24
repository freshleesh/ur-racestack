//! Baseline: the unicorn-pf particle filter (port of the stack's particle_filter) with the
//! stack's `pf.yaml`, fed the same scans and wheel odometry.

use crate::dataset::{interpolate, Dataset};
use crate::runner::{events, Event, RunResult, RunStats};
use std::path::Path;
use std::time::Instant;
use unicorn_pf::{ChaChaPfRng, OccupancyGrid, OdomModel, ParticleFilter, PfParams, ScanInput};
use unicorn_slam::Pose2;

pub fn run_pf(
    d: &Dataset,
    map_yaml: &Path,
    stack: &Path,
    threads: usize,
) -> Result<RunResult, Box<dyn std::error::Error>> {
    let params = PfParams::from_ros_yaml(&std::fs::read_to_string(
        stack.join("stack_master/config/pf.yaml"),
    )?)?;
    let grid = OccupancyGrid::from_map_yaml(map_yaml)?;
    let mut pf = ParticleFilter::new(
        params,
        OdomModel::Velocity,
        &grid,
        ChaChaPfRng::seed(1),
        threads,
    )?;
    let l2b = d.laser_to_base();
    pf.set_base_to_laser(l2b.x, l2b.y, l2b.theta);
    let mut out = Vec::new();
    let mut lat = Vec::new();
    let mut stats = RunStats {
        mode: "pf".into(),
        ..Default::default()
    };
    let mut last_odom = (0.0, 0.0);
    let mut initialised = false;
    for (_, _, e) in events(d) {
        match e {
            Event::Odom(i) => last_odom = (d.odom[i].v, d.odom[i].w),
            Event::Imu(_) => {}
            Event::Scan(i) => {
                let s = &d.scans[i];
                stats.scans += 1;
                if !initialised {
                    let Some(b) = interpolate(&d.truth, s.time) else {
                        continue;
                    };
                    let lp = b.compose(&l2b);
                    pf.initialize_pose(lp.x, lp.y, lp.theta);
                    initialised = true;
                }
                let t0 = Instant::now();
                pf.odom_cb([0.0; 3], last_odom.0, last_odom.1);
                let amax =
                    s.angle_min as f64 + s.angle_increment as f64 * (s.ranges.len() - 1) as f64;
                let up = pf.lidar_cb(&ScanInput {
                    stamp: s.time,
                    angle_min: s.angle_min as f64,
                    angle_max: amax,
                    ranges: &s.ranges,
                })?;
                lat.push(t0.elapsed().as_nanos() as u64);
                if let Some(o) = up.and_then(|u| u.odom) {
                    stats.matched += 1;
                    out.push((s.time, Pose2::new(o.pose[0], o.pose[1], o.pose[2])));
                }
            }
        }
    }
    stats.latency = crate::metrics::latency(&lat);
    Ok(RunResult {
        traj: out,
        stats,
        map: None,
        pbstream: None,
    })
}
