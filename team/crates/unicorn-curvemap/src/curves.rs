//! Closed polylines: resampling, periodic smoothing spline (scipy splprep per=1 via unicorn-globalplan's FITPACK port),
//! orientation, normals.

use unicorn_globalplan::fitpack::splprep_periodic;

pub type Curve = Vec<(f64, f64)>;

/// Equal arc-length samples every ~`ds` around a closed polyline (the closing segment included; at least 8).
pub fn resample_closed(p: &[(f64, f64)], ds: f64) -> Curve {
    let n0 = p.len();
    if n0 < 2 {
        return p.to_vec();
    }
    let mut s = vec![0.0; n0 + 1];
    for i in 0..n0 {
        let (a, b) = (p[i], p[(i + 1) % n0]);
        s[i + 1] = s[i] + (b.0 - a.0).hypot(b.1 - a.1);
    }
    let total = s[n0];
    let n = ((total / ds) as usize).max(8);
    let mut out = Vec::with_capacity(n);
    let mut k = 0;
    for i in 0..n {
        let u = total * i as f64 / n as f64;
        while k + 1 < n0 && s[k + 1] < u {
            k += 1;
        }
        let (a, b) = (p[k], p[(k + 1) % n0]);
        let f = if s[k + 1] > s[k] { (u - s[k]) / (s[k + 1] - s[k]) } else { 0.0 };
        out.push((a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1)));
    }
    out
}

/// Periodic cubic smoothing spline through a closed polyline, resampled every `ds` (curvemap/extract.py
/// `smooth_closed`): the polyline is resampled every 2 cm first; `smooth` None = m · (1 cm)² (removes the cell
/// staircase).
pub fn smooth_closed(p: &[(f64, f64)], smooth: Option<f64>, ds: f64) -> Curve {
    let r = resample_closed(p, 0.02);
    let m = r.len();
    let s = smooth.unwrap_or(m as f64 * 0.01 * 0.01);
    let mut pts: Vec<[f64; 2]> = r.iter().map(|q| [q.0, q.1]).collect();
    pts.push(pts[0]);
    let Ok(tck) = splprep_periodic(&pts, 3, s.max(1e-12)) else {
        return resample_closed(p, ds);
    };
    let dense: Curve = (0..20000)
        .map(|i| {
            let v = tck.eval(i as f64 / 20000.0);
            (v[0], v[1])
        })
        .collect();
    resample_closed(&dense, ds)
}

pub fn signed_area(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    0.5 * (0..n).map(|i| p[i].0 * p[(i + 1) % n].1 - p[(i + 1) % n].0 * p[i].1).sum::<f64>()
}

/// Unit tangents (central differences, wrapping).
pub fn tangents(p: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[(i + n - 1) % n], p[(i + 1) % n]);
            let (tx, ty) = (b.0 - a.0, b.1 - a.1);
            let l = tx.hypot(ty).max(1e-12);
            (tx / l, ty / l)
        })
        .collect()
}

/// Left normals = into the track (curves run with the track on their left).
pub fn normals(p: &[(f64, f64)]) -> Vec<(f64, f64)> {
    tangents(p).into_iter().map(|(tx, ty)| (-ty, tx)).collect()
}

/// `scipy.ndimage.gaussian_filter1d(x, sigma, mode='wrap')` (truncate 4).
pub fn gauss_wrap(x: &[f64], sigma: f64) -> Vec<f64> {
    let n = x.len();
    if n == 0 || sigma <= 0.0 {
        return x.to_vec();
    }
    let rad = (4.0 * sigma + 0.5) as i64;
    let w: Vec<f64> = (-rad..=rad).map(|i| (-0.5 * (i as f64 / sigma).powi(2)).exp()).collect();
    let sw: f64 = w.iter().sum();
    (0..n as i64)
        .map(|i| (-rad..=rad).map(|k| w[(k + rad) as usize] * x[(i + k).rem_euclid(n as i64) as usize]).sum::<f64>() / sw)
        .collect()
}

/// Same orientation as `like` (the sign of the signed area).
pub fn orient_like(mut d: Curve, like: &[(f64, f64)]) -> Curve {
    if signed_area(&d).signum() != signed_area(like).signum() {
        d.reverse();
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smoothing_a_circle_keeps_it() {
        let c: Curve = (0..400).map(|i| {
            let a = i as f64 / 400.0 * std::f64::consts::TAU;
            (2.0 * a.cos(), 2.0 * a.sin())
        }).collect();
        let d = smooth_closed(&c, None, 0.01);
        // scipy (curvemap/extract.py smooth_closed on the same circle): 1256 samples, max |r - 2| 0.02253
        let err = d.iter().map(|p| (p.0.hypot(p.1) - 2.0).abs()).fold(0.0, f64::max);
        assert!((err - 0.02253).abs() < 0.0005, "{err}");
        assert!((d.len() as f64 - 2.0 * std::f64::consts::TAU / 0.01).abs() < 3.0, "{}", d.len());
        assert!(signed_area(&d) > 0.0);
    }

    #[test]
    fn gauss_wrap_keeps_a_constant() {
        let g = gauss_wrap(&[2.0; 50], 3.0);
        assert!(g.iter().all(|v| (v - 2.0).abs() < 1e-12));
    }
}
