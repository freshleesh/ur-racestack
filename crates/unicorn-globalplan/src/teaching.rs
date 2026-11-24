//! The completed parts of `creating_autonomous_car/planner/planner`.
//!
//! `centerline_extractor.py` and `track_bounds.py` are complete. `trajectory_optimizer.py::_optimize` is a
//! student exercise that raises `NotImplementedError`, so only its helpers exist here, and
//! `waypoint_publisher.py` marks `s_m` and `d_m` as TODO. See the report.

use crate::contours::find_contours_ccomp;
use crate::image_ops::{distance_transform_l2_5, morph_open, Gray};
use crate::np::{interp, linspace};
use crate::savgol::savgol3;
use crate::skeleton::skeletonize_lee;
use unicorn_core::math::np_argmin;

/// `TrackBounds._min_distances`: for each waypoint, the distance to the nearest boundary point.
pub fn min_distances(waypoints: &[[f64; 2]], boundary: &[[f64; 2]]) -> Vec<f64> {
    waypoints
        .iter()
        .map(|p| {
            let mut best = f64::INFINITY;
            for q in boundary {
                let d = ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt();
                if d < best {
                    best = d;
                }
            }
            best
        })
        .collect()
}

/// `TrajectoryOptimizer._resample_uniform`: `(x, y, w_r, w_l)` on a closed loop at about `target_ds`.
pub fn resample_uniform(
    x: &[f64],
    y: &[f64],
    w_r: &[f64],
    w_l: &[f64],
    target_ds: f64,
) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
    let n = x.len();
    let mut s = Vec::with_capacity(n + 1);
    let mut acc = 0.0;
    s.push(acc);
    for i in 0..n {
        let j = (i + 1) % n;
        acc += (x[j] - x[i]).hypot(y[j] - y[i]);
        s.push(acc);
    }
    let n_new = ((acc / target_ds).round_ties_even() as usize).max(20);
    // np.linspace(0, L, N, endpoint=False).
    let mut s_new = linspace(0.0, acc, n_new + 1);
    s_new.pop();
    let close = |v: &[f64]| {
        let mut c = v.to_vec();
        c.push(v[0]);
        c
    };
    (
        interp(&s_new, &s, &close(x)),
        interp(&s_new, &s, &close(y)),
        interp(&s_new, &s, &close(w_r)),
        interp(&s_new, &s, &close(w_l)),
    )
}

/// `TrajectoryOptimizer._geom`: heading and signed curvature from centred differences on a closed loop.
pub fn geom(x: &[f64], y: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let n = x.len();
    let mut psi = Vec::with_capacity(n);
    let mut kappa = Vec::with_capacity(n);
    for i in 0..n {
        let (nx, pv) = ((i + 1) % n, (i + n - 1) % n);
        let dx = (x[nx] - x[pv]) * 0.5;
        let dy = (y[nx] - y[pv]) * 0.5;
        let ddx = x[nx] - 2.0 * x[i] + x[pv];
        let ddy = y[nx] - 2.0 * y[i] + y[pv];
        psi.push(dy.atan2(dx));
        let mut denom = (dx * dx + dy * dy).powf(1.5);
        if denom < 1e-9 {
            denom = 1e-9;
        }
        kappa.push((dx * ddy - dy * ddx) / denom);
    }
    (psi, kappa)
}

/// `TrajectoryOptimizer._speed_profile`: cornering limit plus two backward and two forward passes.
pub fn speed_profile(
    x: &[f64],
    y: &[f64],
    kappa: &[f64],
    v_max: f64,
    a_lat_max: f64,
    a_long_max: f64,
) -> Vec<f64> {
    let n = x.len();
    let ds: Vec<f64> = (0..n)
        .map(|i| {
            let j = (i + 1) % n;
            let d = (x[j] - x[i]).hypot(y[j] - y[i]);
            if d < 1e-6 {
                1e-6
            } else {
                d
            }
        })
        .collect();
    let mut v: Vec<f64> = kappa
        .iter()
        .map(|k| {
            let c = (a_lat_max / k.abs().max(1e-6)).sqrt();
            if c < v_max {
                c
            } else {
                v_max
            }
        })
        .collect();
    for _ in 0..2 {
        for i in 0..n {
            let j = (i + n - 1) % n;
            let cap = (v[i] * v[i] + 2.0 * a_long_max * ds[j]).sqrt();
            if cap < v[j] {
                v[j] = cap;
            }
        }
    }
    for _ in 0..2 {
        for i in 0..n {
            let j = (i + 1) % n;
            let cap = (v[i] * v[i] + 2.0 * a_long_max * ds[i]).sqrt();
            if cap < v[j] {
                v[j] = cap;
            }
        }
    }
    v
}

/// `CenterlineExtractor._compute_signed_area`: shoelace over the open polyline. Positive means CCW.
pub fn signed_area(p: &[[f64; 2]]) -> f64 {
    0.5 * p
        .windows(2)
        .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
        .sum::<f64>()
}

/// `CenterlineExtractor._smooth_centerline`, which clamps the filter length where the UNICORN node raises.
pub fn smooth_centerline(c: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let n = c.len();
    let mut fl = if n > 2000 {
        (n / 200) * 10 + 1
    } else if n > 1000 {
        81
    } else if n > 500 {
        41
    } else {
        21
    };
    fl = fl.min(n.saturating_sub(1));
    if fl % 2 == 0 {
        fl = fl.saturating_sub(1);
    }
    if fl < 5 {
        return c.to_vec();
    }
    let half = n / 2;
    let col = |p: &[[f64; 2]], k: usize| p.iter().map(|v| v[k]).collect::<Vec<f64>>();
    let filt = |p: &[[f64; 2]]| -> Option<Vec<[f64; 2]>> {
        let (x, y) = (savgol3(&col(p, 0), fl)?, savgol3(&col(p, 1), fl)?);
        Some(x.into_iter().zip(y).map(|(a, b)| [a, b]).collect())
    };
    let mut shifted = c[half..].to_vec();
    shifted.extend_from_slice(&c[..half]);
    let (Some(mut smooth), Some(smooth2)) = (filt(c), filt(&shifted)) else {
        return c.to_vec();
    };
    // numpy raises when these slices have different lengths; that needs half < fl, a track under ~2 fl
    // points. Returning the plain filter output keeps the library from panicking.
    if half < fl || half + fl > n {
        return smooth;
    }
    smooth[..fl].copy_from_slice(&smooth2[half..half + fl]);
    smooth[n - fl..].copy_from_slice(&smooth2[half - fl..half]);
    smooth
}

/// `CenterlineExtractor._extract_centerline`: the shortest closed contour, in cells. `None` if there is none.
pub fn extract_centerline(skeleton: &Gray, resolution: f64) -> Option<Vec<[f64; 2]>> {
    let closed: Vec<_> = find_contours_ccomp(skeleton)
        .into_iter()
        .filter(|c| !(c.first_child < 0 && c.parent < 0))
        .collect();
    let mut best: Option<(f64, usize)> = None;
    for (i, c) in closed.iter().enumerate() {
        let p = &c.points;
        let mut len = 0.0;
        for k in 0..p.len() {
            let q = p[(k + p.len() - 1) % p.len()];
            len += f64::from(p[k][0] - q[0]).hypot(f64::from(p[k][1] - q[1]));
        }
        len *= resolution;
        if best.is_none_or(|(v, _)| len < v) {
            best = Some((len, i));
        }
    }
    let (_, i) = best?;
    Some(
        closed[i]
            .points
            .iter()
            .map(|p| [f64::from(p[0]), f64::from(p[1])])
            .collect(),
    )
}

/// `CenterlineExtractor._compute_track_widths`. The result stays float32 as in numpy.
pub fn track_widths(
    cells: &[[f64; 2]],
    dist: &[f32],
    h: usize,
    w: usize,
    resolution: f64,
) -> Vec<f64> {
    cells
        .iter()
        .map(|p| {
            let r = (p[1] as i64).clamp(0, h as i64 - 1) as usize;
            let c = (p[0] as i64).clamp(0, w as i64 - 1) as usize;
            f64::from(dist[r * w + c] * resolution as f32)
        })
        .collect()
}

/// Right and left wall, in meters.
pub type Walls = (Vec<[f64; 2]>, Vec<[f64; 2]>);

/// `CenterlineExtractor._extract_wall_boundaries`: `(right, left)`, or `None` with fewer than two contours.
pub fn extract_wall_boundaries(
    opening: &Gray,
    centerline_meter: &[[f64; 2]],
    resolution: f64,
    origin: [f64; 2],
) -> Option<Walls> {
    let contours = find_contours_ccomp(opening);
    if contours.len() < 2 {
        return None;
    }
    // np.argsort(lengths)[::-1]. For fewer than 16 values numpy's sort is a stable insertion sort.
    let mut order: Vec<usize> = (0..contours.len()).collect();
    order.sort_by_key(|&i| contours[i].points.len());
    order.reverse();
    let to_m = |i: usize| -> Vec<[f64; 2]> {
        contours[i]
            .points
            .iter()
            .map(|p| {
                [
                    f64::from(p[0]) * resolution + origin[0],
                    f64::from(p[1]) * resolution + origin[1],
                ]
            })
            .collect()
    };
    let wall_a = to_m(order[0]);
    let wall_b = to_m(order[1]);
    let n = centerline_meter.len();
    let n_samples = n.min(50);
    let step = (n / n_samples.max(1)).max(1);
    let mut right_votes_a = 0usize;
    for i in (0..n).step_by(step) {
        let cl = centerline_meter[i];
        let nx = centerline_meter[(i + 1) % n];
        let (tx, ty) = (nx[0] - cl[0], nx[1] - cl[1]);
        let tl = (tx * tx + ty * ty).sqrt();
        if tl < 1e-6 {
            continue;
        }
        let (tx, ty) = (tx / tl, ty / tl);
        let j = np_argmin(
            wall_a
                .iter()
                .map(|q| ((q[0] - cl[0]).powi(2) + (q[1] - cl[1]).powi(2)).sqrt()),
        )
        .unwrap_or(0);
        let (vx, vy) = (wall_a[j][0] - cl[0], wall_a[j][1] - cl[1]);
        if tx * vy - ty * vx < 0.0 {
            right_votes_a += 1;
        }
    }
    Some(if right_votes_a > n_samples / (2 * step) {
        (wall_a, wall_b)
    } else {
        (wall_b, wall_a)
    })
}

/// Output of `CenterlineExtractor.extract()`, without its CSV files, markers and plots.
#[derive(Debug, Clone)]
pub struct TeachingCenterline {
    pub opening: Gray,
    pub skeleton: Gray,
    pub centerline_smooth: Vec<[f64; 2]>,
    pub centerline_meter: Vec<[f64; 2]>,
    pub widths: Vec<f64>,
    pub bounds: Option<Walls>,
}

/// `CenterlineExtractor.extract`. `img` is the flipped greyscale map. `None` if no closed contour exists.
pub fn extract(
    img: &Gray,
    resolution: f64,
    origin: [f64; 2],
    occupied_thresh: f64,
    reverse: bool,
) -> Option<TeachingCenterline> {
    let threshold = (occupied_thresh * 255.0) as i32;
    let bw = Gray {
        h: img.h,
        w: img.w,
        data: img
            .data
            .iter()
            .map(|&v| if i32::from(v) > threshold { 255 } else { 0 })
            .collect(),
    };
    let opening = morph_open(&bw, 9);
    let skeleton = skeletonize_lee(&opening);
    let cells = extract_centerline(&skeleton, resolution)?;
    let mut centerline_smooth = smooth_centerline(&cells);
    let mut centerline_meter: Vec<[f64; 2]> = centerline_smooth
        .iter()
        .map(|p| [p[0] * resolution + origin[0], p[1] * resolution + origin[1]])
        .collect();
    let is_ccw = signed_area(&centerline_meter) > 0.0;
    if is_ccw == reverse {
        centerline_smooth.reverse();
        centerline_meter.reverse();
    }
    let dist = distance_transform_l2_5(&opening);
    let widths = track_widths(&centerline_smooth, &dist, opening.h, opening.w, resolution);
    let bounds = extract_wall_boundaries(&opening, &centerline_meter, resolution, origin);
    Some(TeachingCenterline {
        opening,
        skeleton,
        centerline_smooth,
        centerline_meter,
        widths,
        bounds,
    })
}

/// The arrays `WaypointPublisher._csv_to_wpnt_array` derives when the CSV lacks them. Its `s_m` is the
/// cumulative Euclidean distance, and `d_m` stays 0, both marked TODO in the original.
pub fn cumulative_s(x: &[f64], y: &[f64]) -> Vec<f64> {
    let mut s = Vec::with_capacity(x.len());
    let mut acc = 0.0;
    for i in 0..x.len() {
        if i > 0 {
            acc += ((x[i] - x[i - 1]).powi(2) + (y[i] - y[i - 1]).powi(2)).sqrt();
        }
        s.push(acc);
    }
    s
}
