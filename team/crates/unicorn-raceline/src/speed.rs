//! Speed profile (speed_profile.py): friction ellipse + optional width / narrow / tight / steering caps + v_max,
//! then braking (backward) and acceleration (forward) passes inside the friction ellipse, closed loop.

/// Which limit binds at a point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Why {
    VMax,
    Width,
    Curvature,
    Narrow,
    Tight,
    Steer,
}

impl Why {
    pub fn name(self) -> &'static str {
        match self {
            Why::VMax => "v_max",
            Why::Width => "width",
            Why::Curvature => "curvature",
            Why::Narrow => "narrow",
            Why::Tight => "tight",
            Why::Steer => "steer",
        }
    }
}

pub struct ProfileIn<'a> {
    pub kappa: &'a [f64],
    pub ds: &'a [f64],
    pub margin: &'a [f64],
    pub a_y: f64,
    pub a_acc: f64,
    pub a_dec: f64,
    pub v_max: f64,
    pub err_per_mps: f64,
    pub v_proven: f64,
    pub v_min: f64,
    pub width_cap: bool,
    pub narrow: Option<&'a [bool]>,
    pub v_narrow: f64,
    pub tight_kappa: f64,
    pub v_tight: f64,
    pub v_steer: Option<&'a [f64]>,
}

/// (v, ax, cap, why)
pub fn profile(a: &ProfileIn) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<Why>) {
    let n = a.kappa.len();
    let mut cap = vec![0.0; n];
    let mut why = vec![Why::Curvature; n];
    for i in 0..n {
        let k = a.kappa[i].abs().max(1e-6);
        let v_lat = (a.a_y / k).sqrt();
        let v_w = if a.width_cap { (if a.margin[i] > 0.0 { a.margin[i] / a.err_per_mps } else { 0.0 }).max(a.v_proven) } else { f64::INFINITY };
        let c = v_lat.min(v_w).min(a.v_max).max(a.v_min);
        cap[i] = c;
        why[i] = if c == a.v_max { Why::VMax } else if v_w <= v_lat { Why::Width } else { Why::Curvature };
        if let Some(nr) = a.narrow {
            if a.v_narrow != 0.0 && nr[i] && cap[i] > a.v_narrow {
                cap[i] = a.v_narrow;
                why[i] = Why::Narrow;
            }
        }
        if a.tight_kappa > 0.0 && a.v_tight != 0.0 && a.kappa[i].abs() >= a.tight_kappa && cap[i] > a.v_tight {
            cap[i] = a.v_tight;
            why[i] = Why::Tight;
        }
        if let Some(vs) = a.v_steer {
            if cap[i] > vs[i] {
                cap[i] = vs[i].max(a.v_min);
                why[i] = Why::Steer;
            }
        }
    }
    let mut v = cap.clone();
    let ax_avail = |vv: f64, kk: f64, acc: f64| {
        let r = vv * vv * kk.abs() / a.a_y;
        acc * (1.0 - r * r).max(0.0).sqrt()
    };
    for _ in 0..3 {
        for j in (0..=2 * n).rev() {
            let (i, i1) = (j % n, (j + 1) % n);
            let vb = (v[i1] * v[i1] + 2.0 * ax_avail(v[i1], a.kappa[i1], a.a_dec) * a.ds[i]).sqrt();
            if vb < v[i] {
                v[i] = vb;
            }
        }
        for j in 0..=2 * n {
            let (i, i0) = (j % n, (j + n - 1) % n);
            let vf = (v[i0] * v[i0] + 2.0 * ax_avail(v[i0], a.kappa[i0], a.a_acc) * a.ds[i0]).sqrt();
            if vf < v[i] {
                v[i] = vf;
            }
        }
    }
    let ax = (0..n).map(|i| (v[(i + 1) % n].powi(2) - v[i].powi(2)) / (2.0 * a.ds[i])).collect();
    (v, ax, cap, why)
}

/// Highest speed at which the servo command the tyre model needs stays within margin × limit (inf = never binding,
/// 0 = the geometry alone needs more).
#[allow(clippy::too_many_arguments)]
pub fn steer_cap(kappa: &[f64], l: f64, d: f64, a_max: f64, c_right: f64, lim_left: f64, lim_right: f64, margin: f64) -> Vec<f64> {
    let v_hi = 20.0;
    kappa
        .iter()
        .map(|&k| {
            let lim = if k >= 0.0 { lim_left } else { lim_right } * margin;
            let c = if k >= 0.0 { 1.0 } else { c_right };
            let need = |v: f64| {
                let ay = v * v * k;
                let wheel = (l * k).atan() + d * ay / (1.0 - (ay / a_max).powi(2)).max(0.15);
                wheel.abs() / c
            };
            if need(0.0) > lim {
                return 0.0;
            }
            if need(v_hi) <= lim {
                return f64::INFINITY;
            }
            let (mut lo, mut hi) = (0.0, v_hi);
            for _ in 0..50 {
                let mid = 0.5 * (lo + hi);
                if need(mid) <= lim {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lo
        })
        .collect()
}

/// Lap time of a profile: Σ ds / mean(v) (v floor 0.1).
pub fn lap_time(ds: &[f64], v: &[f64]) -> f64 {
    let n = v.len();
    (0..n).map(|i| ds[i] / (0.5 * (v[i] + v[(i + 1) % n])).max(0.1)).sum()
}
