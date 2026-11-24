//! Reference lines built from a bare centreline (for tracks without a
//! `global_waypoints.json`), with a constant or curvature-limited speed profile.
//!
//! Limitation: this is a centreline, not an optimised raceline, and the speed profile
//! is a point-mass profile (lateral limit `v^2 |kappa| <= a_lat`, forward/backward
//! passes with constant `a_acc`/`a_dec`). It ignores the vehicle's power curve and
//! combined slip, so lap times on such tracks are not comparable with raceline tracks.

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use unicorn_core::Wpnt;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SpeedProfile {
    Constant {
        v: f64,
    },
    CurvatureLimited {
        v_max: f64,
        a_lat: f64,
        a_acc: f64,
        a_dec: f64,
    },
}

impl Default for SpeedProfile {
    /// Matches the envelope of the shipped map-f IQP raceline (max `v^2 kappa` 4.5 m/s^2,
    /// `ax` within about +4.9/-5.3 m/s^2, top speed 8.7 m/s).
    fn default() -> Self {
        SpeedProfile::CurvatureLimited {
            v_max: 8.0,
            a_lat: 4.5,
            a_acc: 4.5,
            a_dec: 5.0,
        }
    }
}

fn wrap(a: f64) -> f64 {
    let mut a = (a + PI) % (2.0 * PI);
    if a < 0.0 {
        a += 2.0 * PI;
    }
    a - PI
}

/// Waypoints from an open list of centreline points (the loop is closed by appending
/// the first point). `w_right`/`w_left` are the distances to the track bounds.
/// Points closer than 1 mm to their predecessor are dropped. Returns `None` for fewer
/// than four distinct points or non-finite input.
pub fn wpnts_from_centerline(
    xs: &[f64],
    ys: &[f64],
    w_right: &[f64],
    w_left: &[f64],
    smooth_window: usize,
) -> Option<Vec<Wpnt>> {
    let n_in = xs.len().min(ys.len()).min(w_right.len()).min(w_left.len());
    let mut pts: Vec<[f64; 4]> = Vec::with_capacity(n_in);
    for i in 0..n_in {
        let p = [xs[i], ys[i], w_right[i], w_left[i]];
        if p.iter().any(|v| !v.is_finite()) {
            return None;
        }
        if pts
            .last()
            .is_none_or(|q: &[f64; 4]| (q[0] - p[0]).hypot(q[1] - p[1]) > 1e-3)
        {
            pts.push(p);
        }
    }
    // Drop a closing duplicate if the input already repeats the first point.
    while pts.len() > 1 {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        if (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-3 {
            pts.pop();
        } else {
            break;
        }
    }
    let n = pts.len();
    if n < 4 {
        return None;
    }
    let at = |i: isize| pts[i.rem_euclid(n as isize) as usize];
    let mut s = vec![0.0; n + 1];
    for i in 0..n {
        let (a, b) = (at(i as isize), at(i as isize + 1));
        s[i + 1] = s[i] + (b[0] - a[0]).hypot(b[1] - a[1]);
    }
    let psi: Vec<f64> = (0..n as isize)
        .map(|i| {
            let (a, b) = (at(i - 1), at(i + 1));
            (b[1] - a[1]).atan2(b[0] - a[0])
        })
        .collect();
    let seg = |i: usize| s[i + 1] - s[i];
    let raw_k: Vec<f64> = (0..n)
        .map(|i| {
            let (im, ip) = ((i + n - 1) % n, (i + 1) % n);
            let ds = seg(im) + seg(i);
            if ds > 0.0 {
                wrap(psi[ip] - psi[im]) / ds
            } else {
                0.0
            }
        })
        .collect();
    let half = (smooth_window / 2) as isize;
    let kappa: Vec<f64> = (0..n as isize)
        .map(|i| {
            let mut acc = 0.0;
            for k in -half..=half {
                acc += raw_k[(i + k).rem_euclid(n as isize) as usize];
            }
            acc / (2 * half + 1) as f64
        })
        .collect();
    let mut out: Vec<Wpnt> = (0..n)
        .map(|i| Wpnt {
            id: i as i32,
            s_m: s[i],
            d_m: 0.0,
            x_m: pts[i][0],
            y_m: pts[i][1],
            d_right: pts[i][2],
            d_left: pts[i][3],
            psi_rad: psi[i],
            kappa_radpm: kappa[i],
            vx_mps: 0.0,
            ax_mps2: 0.0,
        })
        .collect();
    let mut close = out[0];
    close.id = n as i32;
    close.s_m = s[n];
    out.push(close);
    Some(out)
}

/// Fills `vx_mps` and `ax_mps2` of a closed loop (last point repeats the first).
pub fn apply_speed_profile(w: &mut [Wpnt], profile: SpeedProfile) {
    let n = w.len();
    if n < 2 {
        return;
    }
    match profile {
        SpeedProfile::Constant { v } => {
            for p in w.iter_mut() {
                p.vx_mps = v;
                p.ax_mps2 = 0.0;
            }
        }
        SpeedProfile::CurvatureLimited {
            v_max,
            a_lat,
            a_acc,
            a_dec,
        } => {
            let m = n - 1; // distinct points
            let mut v: Vec<f64> = w[..m]
                .iter()
                .map(|p| {
                    let k = p.kappa_radpm.abs();
                    if k > 1e-9 {
                        (a_lat / k).sqrt().min(v_max)
                    } else {
                        v_max
                    }
                })
                .collect();
            let seg: Vec<f64> = w
                .windows(2)
                .map(|p| (p[1].s_m - p[0].s_m).max(1e-6))
                .collect();
            let ds = |i: usize| seg[i];
            // Two laps of each pass settle the wrap-around.
            for _ in 0..2 {
                for k in 0..m {
                    let (i, j) = (k, (k + 1) % m);
                    let lim = (v[i] * v[i] + 2.0 * a_acc * ds(i)).sqrt();
                    if v[j] > lim {
                        v[j] = lim;
                    }
                }
            }
            for _ in 0..2 {
                for k in (0..m).rev() {
                    let (i, j) = (k, (k + 1) % m);
                    let lim = (v[j] * v[j] + 2.0 * a_dec * ds(i)).sqrt();
                    if v[i] > lim {
                        v[i] = lim;
                    }
                }
            }
            for i in 0..m {
                let j = (i + 1) % m;
                w[i].vx_mps = v[i];
                w[i].ax_mps2 = (v[j] * v[j] - v[i] * v[i]) / (2.0 * ds(i));
            }
            w[m].vx_mps = v[0];
            w[m].ax_mps2 = w[0].ax_mps2;
        }
    }
}

/// Lap time of a speed profile along its own line (sum of `ds / mean v`).
pub fn profile_lap_time(w: &[Wpnt]) -> f64 {
    w.windows(2)
        .map(|p| {
            let v = 0.5 * (p[0].vx_mps + p[1].vx_mps);
            (p[1].s_m - p[0].s_m) / v.max(1e-3)
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle(r: f64, n: usize) -> (Vec<f64>, Vec<f64>) {
        (0..n)
            .map(|i| {
                let a = i as f64 / n as f64 * 2.0 * PI;
                (r * a.cos(), r * a.sin())
            })
            .unzip()
    }

    #[test]
    fn circle_curvature_and_heading() {
        let (x, y) = circle(5.0, 300);
        let w = vec![1.0; 300];
        let wp = wpnts_from_centerline(&x, &y, &w, &w, 5).unwrap();
        assert_eq!(wp.len(), 301);
        for p in &wp[..300] {
            assert!((p.kappa_radpm - 0.2).abs() < 1e-3, "{}", p.kappa_radpm);
        }
        // Counter-clockwise: heading at (5, 0) is +y.
        assert!((wp[0].psi_rad - PI / 2.0).abs() < 1e-3);
        assert!((wp[300].s_m - 2.0 * PI * 5.0).abs() < 0.01);
    }

    #[test]
    fn curvature_limited_profile_respects_limits() {
        let (x, y) = circle(5.0, 300);
        let w = vec![1.0; 300];
        let mut wp = wpnts_from_centerline(&x, &y, &w, &w, 5).unwrap();
        apply_speed_profile(&mut wp, SpeedProfile::default());
        let v = (4.5f64 / 0.2).sqrt();
        for p in &wp {
            assert!((p.vx_mps - v).abs() < 0.02, "{}", p.vx_mps);
        }
        apply_speed_profile(&mut wp, SpeedProfile::Constant { v: 2.0 });
        assert!((profile_lap_time(&wp) - 2.0 * PI * 5.0 / 2.0).abs() < 0.01);
    }

    #[test]
    fn rejects_bad_input() {
        assert!(wpnts_from_centerline(&[0.0, 1.0], &[0.0, 0.0], &[1.0; 2], &[1.0; 2], 3).is_none());
        let (mut x, y) = circle(5.0, 20);
        x[3] = f64::NAN;
        assert!(wpnts_from_centerline(&x, &y, &[1.0; 20], &[1.0; 20], 3).is_none());
    }
}
