//! Code the spline nodes share. The Python repeats these blocks in every node.

use crate::error::PlannerError;
use crate::grid_filter::GridFilter;
use crate::interp::BPolyCubic;
use crate::np::{linspace, py_int, s_to_index};
use crate::tph::calc_head_curv_num;
use std::f64::consts::FRAC_PI_2;
use unicorn_core::{FrenetConverter, Wpnt};

/// Values `gb_cb` latches from the first `/global_waypoints` message.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbMeta {
    pub vmax: f64,
    pub max_idx: i64,
    pub max_s: f64,
}

impl GbMeta {
    pub fn from_wpnts(wpnts: &[Wpnt]) -> Result<Self, PlannerError> {
        let last = wpnts
            .last()
            .ok_or(PlannerError::BadWaypoints("empty /global_waypoints"))?;
        // np.max: NaN wins.
        let vmax = wpnts
            .iter()
            .map(|w| w.vx_mps)
            .fold(f64::NEG_INFINITY, |a, b| {
                if a.is_nan() || b.is_nan() {
                    f64::NAN
                } else {
                    a.max(b)
                }
            });
        Ok(Self {
            vmax,
            max_idx: i64::from(last.id),
            max_s: last.s_m,
        })
    }
}

pub fn converter_from(wpnts: &[Wpnt], with_psi: bool) -> Result<FrenetConverter, PlannerError> {
    let x: Vec<f64> = wpnts.iter().map(|w| w.x_m).collect();
    let y: Vec<f64> = wpnts.iter().map(|w| w.y_m).collect();
    if with_psi {
        let psi: Vec<f64> = wpnts.iter().map(|w| w.psi_rad).collect();
        Ok(FrenetConverter::new(&x, &y, Some(&psi))?)
    } else {
        Ok(FrenetConverter::new(&x, &y, None)?)
    }
}

/// `wpnts[idx]` with Python's bounds, including negative indices.
pub fn wpnt_at<'a>(
    wpnts: &'a [Wpnt],
    idx: i64,
    what: &'static str,
) -> Result<&'a Wpnt, PlannerError> {
    let n = wpnts.len() as i64;
    let i = if idx < 0 { idx + n } else { idx };
    if i < 0 || i >= n {
        return Err(PlannerError::Index {
            what,
            index: idx,
            len: wpnts.len(),
        });
    }
    Ok(&wpnts[i as usize])
}

/// `gb_wpnts[1].s_m - gb_wpnts[0].s_m`.
pub fn wpnt_spacing(wpnts: &[Wpnt]) -> Result<f64, PlannerError> {
    if wpnts.len() < 2 {
        return Err(PlannerError::Index {
            what: "gb_wpnts[1]",
            index: 1,
            len: wpnts.len(),
        });
    }
    Ok(wpnts[1].s_m - wpnts[0].s_m)
}

/// `[cos(a), sin(a)]`.
#[inline]
pub fn unit_vector(a: f64) -> [f64; 2] {
    [a.cos(), a.sin()]
}

/// The block every BPoly node repeats: chord-length parametrise `points`, build a cubic Hermite
/// per axis with `tangents * scale`, and sample `int(l / spacing)` points.
pub fn hermite_samples(
    points: &[[f64; 2]],
    tangents: &[[f64; 2]],
    scale: f64,
    spacing: f64,
) -> Result<Vec<[f64; 2]>, PlannerError> {
    let mut d = Vec::with_capacity(points.len());
    d.push(0.0);
    for w in points.windows(2) {
        let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
        d.push(d[d.len() - 1] + (dx * dx + dy * dy).sqrt());
    }
    let l = d[d.len() - 1];
    let n_samples = py_int(l / spacing, "nSamples")?;
    if n_samples < 0 {
        // np.linspace raises on a negative count.
        return Err(PlannerError::BadWaypoints("negative waypoint spacing"));
    }
    let s = linspace(0.0, l, n_samples as usize);
    let axis = |a: usize| -> Vec<[f64; 2]> {
        points
            .iter()
            .zip(tangents)
            .map(|(p, t)| [p[a], t[a] * scale])
            .collect()
    };
    let px = BPolyCubic::from_derivatives(&d, &axis(0))?;
    let py = BPolyCubic::from_derivatives(&d, &axis(1))?;
    Ok(s.iter().map(|&t| [px.eval(t), py.eval(t)]).collect())
}

/// How a node sets `vx_mps` on its path.
#[derive(Debug, Clone, Copy)]
pub enum PathSpeed {
    /// `v=2` hard-coded in the static and start nodes.
    Constant(f64),
    /// `gb_wpnts[i].vx_mps`, scaled by this factor (recovery).
    GlobalScaled(f64),
}

/// The block that turns samples into waypoints. Any sample outside the eroded map voids the path,
/// which comes back as `None`.
pub fn samples_to_wpnts(
    samples: &[[f64; 2]],
    converter: &FrenetConverter,
    map: &GridFilter,
    gb: &[Wpnt],
    spacing: f64,
    max_idx: i64,
    speed: PathSpeed,
) -> Result<Option<Vec<Wpnt>>, PlannerError> {
    // The original converts all samples first, and `FrenetConverter` raises on NaN.
    if samples.iter().any(|p| p[0].is_nan() || p[1].is_nan()) {
        return Err(PlannerError::NonFinite("FrenetConverter input"));
    }
    let (psi, kappa) = calc_head_curv_num(samples, 0.1)?;
    let mut out = Vec::with_capacity(samples.len());
    for (i, p) in samples.iter().enumerate() {
        let (s, d) = converter.get_frenet(p[0], p[1]);
        let gb_i = s_to_index(s, spacing, max_idx, "gb_wpnt_i")?;
        if !map.is_point_inside(p[0], p[1])? {
            return Ok(None);
        }
        let vx_mps = match speed {
            PathSpeed::Constant(v) => {
                // The original still reads this waypoint for its marker colour.
                wpnt_at(gb, gb_i, "gb_wpnts[gb_wpnt_i]")?;
                v
            }
            PathSpeed::GlobalScaled(f) => {
                let v = wpnt_at(gb, gb_i, "gb_wpnts[gb_wpnt_i]")?.vx_mps;
                if f == 1.0 {
                    v
                } else {
                    v * f
                }
            }
        };
        out.push(Wpnt {
            id: i as i32,
            x_m: p[0],
            y_m: p[1],
            s_m: s,
            d_m: d,
            vx_mps,
            psi_rad: psi[i] + FRAC_PI_2,
            kappa_radpm: kappa[i],
            ..Wpnt::default()
        });
    }
    Ok(Some(out))
}

/// `transforms3d.euler.quat2euler([w, x, y, z])[2]` (axes `sxyz`), as the nodes compute yaw.
pub fn quat2euler_yaw(w: f64, x: f64, y: f64, z: f64) -> f64 {
    let nq = w * w + x * x + y * y + z * z;
    if nq < f64::EPSILON {
        return 0.0;
    }
    let s = 2.0 / nq;
    let (ys, zs) = (y * s, z * s);
    let m00 = 1.0 - (y * ys + z * zs);
    let m10 = x * ys + w * zs;
    if (m00 * m00 + m10 * m10).sqrt() > f64::EPSILON * 4.0 {
        m10.atan2(m00)
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yaw_matches_simple_rotation() {
        let a: f64 = 0.7;
        assert!((quat2euler_yaw((a / 2.0).cos(), 0.0, 0.0, (a / 2.0).sin()) - a).abs() < 1e-12);
        assert_eq!(quat2euler_yaw(0.0, 0.0, 0.0, 0.0), 0.0);
    }

    #[test]
    fn index_rules_follow_python() {
        let w = vec![Wpnt::default(); 3];
        assert!(wpnt_at(&w, -1, "t").is_ok());
        assert!(wpnt_at(&w, 3, "t").is_err());
        assert!(wpnt_at(&w, -4, "t").is_err());
    }
}
