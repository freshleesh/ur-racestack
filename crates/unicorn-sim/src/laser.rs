//! 2D LiDAR simulation by ray marching over the distance transform
//! (`f110_gym/envs/laser_models.py`).

use crate::map::GridMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub struct ScanSimulator {
    pub num_beams: usize,
    pub fov: f64,
    pub eps: f64,
    pub max_range: f64,
    theta_dis: usize,
    theta_index_increment: f64,
    sines: Vec<f64>,
    cosines: Vec<f64>,
}

impl ScanSimulator {
    pub fn new(num_beams: usize, fov: f64) -> Self {
        Self::with_params(num_beams, fov, 0.0001, 2000, 30.0)
    }

    pub fn with_params(
        num_beams: usize,
        fov: f64,
        eps: f64,
        theta_dis: usize,
        max_range: f64,
    ) -> Self {
        assert!(num_beams >= 2, "a scan needs at least two beams");
        let angle_increment = fov / (num_beams - 1) as f64;
        // np.linspace(0, 2pi, n) includes the endpoint, so the table step is 2pi/(n-1).
        let step = TAU / (theta_dis - 1) as f64;
        let sines = (0..theta_dis).map(|i| (i as f64 * step).sin()).collect();
        let cosines = (0..theta_dis).map(|i| (i as f64 * step).cos()).collect();
        Self {
            num_beams,
            fov,
            eps,
            max_range,
            theta_dis,
            theta_index_increment: theta_dis as f64 * angle_increment / TAU,
            sines,
            cosines,
        }
    }

    /// Noise-free scan from `pose = [x, y, theta]` of the laser frame into `out`.
    pub fn scan_into(&self, map: &GridMap, pose: [f64; 3], out: &mut [f64]) {
        assert_eq!(out.len(), self.num_beams);
        let dis = self.theta_dis as f64;
        let mut idx = dis * (pose[2] - self.fov / 2.0) / TAU;
        idx %= dis;
        while idx < 0.0 {
            idx += dis;
        }
        for range in out.iter_mut() {
            let i = idx as usize;
            *range = self.trace_ray(map, pose[0], pose[1], self.sines[i], self.cosines[i]);
            idx += self.theta_index_increment;
            while idx >= dis {
                idx -= dis;
            }
        }
    }

    #[inline]
    fn trace_ray(&self, map: &GridMap, mut x: f64, mut y: f64, s: f64, c: f64) -> f64 {
        let mut d = map.distance_at(x, y);
        let mut total = d;
        while d > self.eps && total <= self.max_range {
            x += d * c;
            y += d * s;
            d = map.distance_at(x, y);
            total += d;
        }
        total.min(self.max_range)
    }
}

/// Per-beam geometry shared by every agent's collision check and overlay.
pub struct BeamTable {
    pub angles: Vec<f64>,
    pub cosines: Vec<f64>,
    pub side_distances: Vec<f64>,
}

impl BeamTable {
    pub fn new(num_beams: usize, fov: f64, width: f64, lf: f64, lr: f64) -> Self {
        let inc = fov / (num_beams - 1) as f64;
        let side = width / 2.0;
        let fr = (lf + lr) / 2.0;
        let mut angles = Vec::with_capacity(num_beams);
        let mut cosines = Vec::with_capacity(num_beams);
        let mut side_distances = Vec::with_capacity(num_beams);
        for i in 0..num_beams {
            let a = -fov / 2.0 + i as f64 * inc;
            angles.push(a);
            cosines.push(a.cos());
            let dist = if a > 0.0 {
                if a < FRAC_PI_2 {
                    (side / a.sin()).min(fr / a.cos())
                } else {
                    (side / (a - FRAC_PI_2).cos()).min(fr / (a - FRAC_PI_2).sin())
                }
            } else if a > -FRAC_PI_2 {
                (side / (-a).sin()).min(fr / a.cos())
            } else {
                (side / (-a - FRAC_PI_2).cos()).min(fr / (-a - FRAC_PI_2).sin())
            };
            side_distances.push(dist);
        }
        Self {
            angles,
            cosines,
            side_distances,
        }
    }
}

/// Instantaneous time-to-collision test against the environment.
pub fn check_ttc(scan: &[f64], vel: f64, beams: &BeamTable, ttc_thresh: f64) -> bool {
    if vel == 0.0 {
        return false;
    }
    scan.iter().enumerate().any(|(i, &r)| {
        let ttc = (r - beams.side_distances[i]) / (vel * beams.cosines[i]);
        ttc < ttc_thresh && ttc >= 0.0
    })
}

#[inline]
fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn get_range(o: [f64; 2], beam_theta: f64, va: [f64; 2], vb: [f64; 2]) -> f64 {
    let v1 = [o[0] - va[0], o[1] - va[1]];
    let v2 = [vb[0] - va[0], vb[1] - va[1]];
    let v3 = [
        (beam_theta + FRAC_PI_2).cos(),
        (beam_theta + FRAC_PI_2).sin(),
    ];
    let denom = v2[0] * v3[0] + v2[1] * v3[1];
    if denom.abs() > 0.0 {
        let d1 = cross(v2, v1) / denom;
        let d2 = (v1[0] * v3[0] + v1[1] * v3[1]) / denom;
        if d1 >= 0.0 && (0.0..=1.0).contains(&d2) {
            return d1;
        }
        f64::INFINITY
    } else {
        let ba = [va[0] - o[0], va[1] - o[1]];
        let ca = [o[0] - vb[0], o[1] - vb[1]];
        if cross(ba, ca).abs() < 1e-8 {
            let da = (va[0] - o[0]).hypot(va[1] - o[1]);
            let db = (vb[0] - o[0]).hypot(vb[1] - o[1]);
            da.min(db)
        } else {
            f64::INFINITY
        }
    }
}

fn nearest_beam(angles: &[f64], target: f64) -> usize {
    let mut best = 0;
    let mut best_d = f64::INFINITY;
    for (i, &a) in angles.iter().enumerate() {
        let d = (a - target).abs();
        if d < best_d {
            best_d = d;
            best = i;
        }
    }
    best
}

/// Overlays another vehicle's body onto `scan`. The original casts from the scanning car's
/// base link, not its laser frame; this is preserved so scans stay identical.
pub fn ray_cast_agent(
    pose: [f64; 3],
    scan: &mut [f64],
    beams: &BeamTable,
    vertices: &[[f64; 2]; 4],
) {
    let o = [pose[0], pose[1]];
    let ego_heading = pose[2].sin().atan2(pose[2].cos());
    let mut min_i = usize::MAX;
    let mut max_i = 0;
    for v in vertices {
        let mut angle = ego_heading - (v[1] - o[1]).atan2(v[0] - o[0]);
        if angle > PI {
            angle -= TAU;
        } else if angle < -PI {
            angle += TAU;
        }
        let i = nearest_beam(&beams.angles, -angle);
        min_i = min_i.min(i);
        max_i = max_i.max(i);
    }
    for i in min_i..=max_i {
        for j in 0..4 {
            let r = get_range(
                o,
                pose[2] + beams.angles[i],
                vertices[j],
                vertices[(j + 1) % 4],
            );
            if r < scan[i] {
                scan[i] = r;
            }
        }
    }
}
