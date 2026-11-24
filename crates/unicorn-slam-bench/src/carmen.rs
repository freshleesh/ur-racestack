//! CARMEN log reader (`FLASER`, `ROBOTLASER1`, `ODOM` lines) and the Kümmerle et al. 2009
//! relation-based error metric. Logs and relation files are untrusted input: line lengths,
//! beam counts and line counts are capped, malformed lines are skipped and counted.

use crate::dataset::{Dataset, Meta, Odom};
use serde::Serialize;
use unicorn_slam::geometry::normalize_angle;
use unicorn_slam::range_data::LaserScan;
use unicorn_slam::Pose2;

const MAX_LINE: usize = 64 * 1024;
const MAX_LINES: usize = 5_000_000;
const MAX_BEAMS: usize = 4096;
/// Per-beam time. CARMEN logs do not store it. Tried and reverted (docs/slam/RESULTS.md):
/// the SICK 75 Hz sweep (1/(75·360) s per degree) made our Intel result worse
/// (0.025 -> 0.051 m, n = 1) and Cartographer still dropped subdivisions because the logs
/// contain scans closer together than one sweep (Intel: 631 non-monotonic stamps). So no
/// beam timing is assumed, and Cartographer runs with one subdivision per scan on these logs.
const SICK_TIME_PER_DEG: f64 = 0.0;
/// The SICK LMS 2xx sweep (75 Hz mirror), used when the beam timing is requested.
pub const SICK_SWEEP_TIME_PER_DEG: f64 = 1.0 / (75.0 * 360.0);

#[derive(Debug, Default, Serialize)]
pub struct ParseStats {
    pub lines: usize,
    pub scans: usize,
    pub odom: usize,
    pub skipped: usize,
}

fn nums(it: &mut std::str::SplitWhitespace, n: usize) -> Option<Vec<f64>> {
    let mut v = Vec::with_capacity(n);
    for _ in 0..n {
        v.push(it.next()?.parse::<f64>().ok().filter(|x| x.is_finite())?);
    }
    Some(v)
}

/// Parses a CARMEN log. Scan poses from the log (odometry) become `Odom` records at the
/// scan times. `max_range_valid`: readings at or above it are "no return".
pub fn parse_clf(text: &str, name: &str, max_range_valid: f64) -> (Dataset, ParseStats) {
    parse_clf_timed(text, name, max_range_valid, SICK_TIME_PER_DEG)
}

/// As [`parse_clf`] with a per-degree beam time (0 = none).
pub fn parse_clf_timed(
    text: &str,
    name: &str,
    max_range_valid: f64,
    time_per_deg: f64,
) -> (Dataset, ParseStats) {
    let mut d = Dataset {
        meta: Meta {
            name: name.into(),
            version: "carmen-3".into(),
            source: "carmen-clf".into(),
            laser_to_base: [0.0; 3],
            scan_hz: 5.0,
            range_max: max_range_valid,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut st = ParseStats::default();
    let mut last_odom: Option<Pose2> = None;
    for line in text.lines().take(MAX_LINES) {
        st.lines += 1;
        if line.len() > MAX_LINE {
            st.skipped += 1;
            continue;
        }
        let mut it = line.split_whitespace();
        let ok = match it.next() {
            Some("FLASER") => (|| {
                let n = it
                    .next()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n > 0 && n <= MAX_BEAMS)?;
                let r = nums(&mut it, n)?;
                let p = nums(&mut it, 6)?; // laser pose (x y th), odom pose (x y th)
                let t = nums(&mut it, 1)?[0];
                let fov = std::f64::consts::PI;
                // 180 readings at 1° (or 181 including both ends).
                let inc = if n == 181 {
                    fov / 180.0
                } else {
                    fov / n as f64
                };
                d.scans.push(LaserScan {
                    time: t,
                    angle_min: (-fov / 2.0) as f32,
                    angle_increment: inc as f32,
                    time_increment: (inc.to_degrees() * time_per_deg) as f32,
                    ranges: r
                        .iter()
                        .map(|&x| {
                            if x >= max_range_valid || x <= 0.0 {
                                f32::INFINITY
                            } else {
                                x as f32
                            }
                        })
                        .collect(),
                });
                let op = Pose2::new(p[3], p[4], p[5]);
                d.odom.push(Odom {
                    time: t,
                    pose: op,
                    v: 0.0,
                    w: 0.0,
                });
                last_odom = Some(op);
                st.scans += 1;
                Some(())
            })(),
            Some("ROBOTLASER1") => (|| {
                let h = nums(&mut it, 6)?; // type start fov res maxrange accuracy
                let _remission_mode = it.next()?;
                let n = it
                    .next()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n > 0 && n <= MAX_BEAMS)?;
                let r = nums(&mut it, n)?;
                let nr = it
                    .next()?
                    .parse::<usize>()
                    .ok()
                    .filter(|&n| n <= MAX_BEAMS)?;
                nums(&mut it, nr)?;
                let p = nums(&mut it, 6)?; // laser pose, robot pose
                nums(&mut it, 5)?;
                let t = nums(&mut it, 1)?[0];
                let maxr = h[4].min(max_range_valid);
                d.scans.push(LaserScan {
                    time: t,
                    angle_min: h[1] as f32,
                    angle_increment: h[3] as f32,
                    time_increment: (h[3].to_degrees() * time_per_deg) as f32,
                    ranges: r
                        .iter()
                        .map(|&x| {
                            if x >= maxr || x <= 0.0 {
                                f32::INFINITY
                            } else {
                                x as f32
                            }
                        })
                        .collect(),
                });
                // Laser offset in the robot frame (constant for these logs).
                let lp = Pose2::new(p[0], p[1], p[2]);
                let rp = Pose2::new(p[3], p[4], p[5]);
                let off = rp.between(&lp);
                d.meta.laser_to_base = [off.x, off.y, off.theta];
                d.odom.push(Odom {
                    time: t,
                    pose: rp,
                    v: 0.0,
                    w: 0.0,
                });
                last_odom = Some(rp);
                st.scans += 1;
                Some(())
            })(),
            Some("ODOM")
                if std::env::var("UR_SLAM_CARMEN_NO_ODOM_LINES").is_ok_and(|v| v == "1") =>
            {
                Some(())
            }
            Some("ODOM") => (|| {
                let v = nums(&mut it, 7)?; // x y th tv rv accel timestamp
                let p = Pose2::new(v[0], v[1], v[2]);
                d.odom.push(Odom {
                    time: v[6],
                    pose: p,
                    v: v[3],
                    w: v[4],
                });
                last_odom = Some(p);
                st.odom += 1;
                Some(())
            })(),
            _ => Some(()),
        };
        if ok.is_none() {
            st.skipped += 1;
        }
    }
    let _ = last_odom;
    d.scans.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    d.odom.sort_by(|a, b| a.time.partial_cmp(&b.time).unwrap());
    d.odom.dedup_by(|a, b| a.time <= b.time);
    (d, st)
}

#[derive(Debug, Clone, Copy)]
pub struct Relation {
    pub t1: f64,
    pub t2: f64,
    pub rel: Pose2,
}

pub fn parse_relations(text: &str) -> Vec<Relation> {
    text.lines()
        .take(MAX_LINES)
        .filter(|l| l.len() < 1024)
        .filter_map(|l| {
            let v: Vec<f64> = l
                .split_whitespace()
                .filter_map(|x| x.parse().ok())
                .collect();
            (v.len() >= 8 && v.iter().all(|x| x.is_finite())).then(|| Relation {
                t1: v[0],
                t2: v[1],
                rel: Pose2::new(v[2], v[3], v[7]),
            })
        })
        .collect()
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct RelationMetrics {
    pub n: usize,
    pub n_missing: usize,
    pub trans_abs_mean_m: f64,
    pub trans_abs_std_m: f64,
    pub trans_sq_mean_m2: f64,
    pub rot_abs_mean_deg: f64,
    pub rot_abs_std_deg: f64,
    pub rot_sq_mean_deg2: f64,
    pub trans_max_m: f64,
}

/// Kümmerle et al. 2009: error of each relation `δ_ij ⊖ δ*_ij` on the estimated poses.
/// Poses are interpolated between trajectory nodes (scans dropped by the motion filter are
/// not nodes), as Cartographer's own relations-metrics tool does; relations outside the
/// trajectory's time span count as missing.
pub fn relation_error(est: &[(f64, Pose2)], rels: &[Relation]) -> RelationMetrics {
    let find = |t: f64| -> Option<Pose2> { crate::dataset::interpolate(est, t) };
    let mut tr = Vec::new();
    let mut ro = Vec::new();
    let mut miss = 0;
    for r in rels {
        let (Some(a), Some(b)) = (find(r.t1), find(r.t2)) else {
            miss += 1;
            continue;
        };
        let d = a.between(&b);
        let e = r.rel.between(&d);
        tr.push(e.norm());
        ro.push(normalize_angle(e.theta).abs().to_degrees());
    }
    let ms = |v: &[f64]| -> (f64, f64, f64) {
        let n = v.len().max(1) as f64;
        let m = v.iter().sum::<f64>() / n;
        let sd = (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / n).sqrt();
        (m, sd, v.iter().map(|x| x * x).sum::<f64>() / n)
    };
    let (tm, ts, tq) = ms(&tr);
    let (rm, rs, rq) = ms(&ro);
    RelationMetrics {
        n: tr.len(),
        n_missing: miss,
        trans_abs_mean_m: tm,
        trans_abs_std_m: ts,
        trans_sq_mean_m2: tq,
        rot_abs_mean_deg: rm,
        rot_abs_std_deg: rs,
        rot_sq_mean_deg2: rq,
        trans_max_m: tr.iter().cloned().fold(0.0, f64::max),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_flaser_and_relations() {
        let log = "# comment\nFLASER 3 1.0 2.0 90.0 0.1 0.2 0.3 0.1 0.2 0.3 12.5 host 12.6\nODOM 1 2 0.5 0.1 0.0 0 13.0 host 13.1\nFLASER 2 bad\n";
        let (d, st) = parse_clf(log, "t", 80.0);
        assert_eq!(st.scans, 1);
        assert_eq!(st.odom, 1);
        assert_eq!(st.skipped, 1);
        assert_eq!(d.scans[0].ranges[2], f32::INFINITY);
        let rels = parse_relations("12.5 13.0 1 0 0 0 0 0.1\n");
        let est = vec![(12.5, Pose2::IDENTITY), (13.0, Pose2::new(1.0, 0.0, 0.1))];
        let m = relation_error(&est, &rels);
        assert_eq!(m.n, 1);
        assert!(m.trans_abs_mean_m < 1e-12);
    }
}
