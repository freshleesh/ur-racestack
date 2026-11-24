//! Port of `race_utils/f110_utils/libs/vel_planner/vel_planner/vel_planner.py`: the forward-backward
//! velocity profile. UNICORN's version adds a separate braking limit `b_ax_max_machines` to TPH's solver.

use crate::np::{amin, interp, interp1};

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum VelError {
    /// `RuntimeError` raised by the original's input checks, with its text.
    #[error("{0}")]
    Input(&'static str),
    /// The original's `math.sqrt` raises `ValueError` here.
    #[error("velocity profile needs the square root of a negative number at point {0}")]
    NegativeRadicand(usize),
}

/// Either a ggv diagram shared by all points or per-point `[ax_max, ay_max]`.
#[derive(Debug, Clone, Copy)]
pub enum GgSource<'a> {
    /// `[vx, ax_max, ay_max]`.
    Ggv(&'a [[f64; 3]]),
    LocGg(&'a [[f64; 2]]),
}

#[derive(Debug, Clone, Copy)]
pub struct VelInput<'a> {
    pub gg: GgSource<'a>,
    /// `[vx, ax_max_machines]`.
    pub ax_max_machines: &'a [[f64; 2]],
    pub b_ax_max_machines: &'a [[f64; 2]],
    pub kappa: &'a [f64],
    pub el_lengths: &'a [f64],
    pub closed: bool,
    pub drag_coeff: f64,
    pub m_veh: f64,
    pub v_max: Option<f64>,
    pub dyn_model_exp: f64,
    pub mu: Option<&'a [f64]>,
    pub v_start: Option<f64>,
    pub v_end: Option<f64>,
    pub filt_window: Option<usize>,
}

fn columns<const N: usize>(rows: &[[f64; N]], c: usize) -> Vec<f64> {
    rows.iter().map(|r| r[c]).collect()
}

/// Lookup tables for `calc_ax_poss`, split into columns once instead of per call.
struct Tables {
    gg_v: Vec<f64>,
    gg_ax: Vec<f64>,
    gg_ay: Vec<f64>,
    m_v: Vec<f64>,
    m_ax: Vec<f64>,
    b_v: Vec<f64>,
    b_ax: Vec<f64>,
    loc: Option<Vec<[f64; 2]>>,
    drag_coeff: f64,
    m_veh: f64,
    dyn_model_exp: f64,
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    AccelForw,
    DecelBackw,
}

impl Tables {
    /// `calc_ax_poss`. `idx` picks the row of `p_ggv`, which matters in `loc_gg` mode only.
    fn ax_poss(&self, vx_start: f64, radius: f64, idx: usize, mu: f64, mode: Mode) -> f64 {
        let (ax_lim, ay_lim) = match &self.loc {
            Some(loc) => {
                let r = loc[idx % loc.len()];
                (r[0], r[1])
            }
            None => (
                interp1(vx_start, &self.gg_v, &self.gg_ax),
                interp1(vx_start, &self.gg_v, &self.gg_ay),
            ),
        };
        let mut ax_max_tires = mu * ax_lim;
        let ay_max_tires = mu * ay_lim;
        let ay_used = vx_start * vx_start / radius;
        if ax_max_tires < 0.0 {
            ax_max_tires *= -1.0;
        }
        let radicand = 1.0 - (ay_used / ay_max_tires).powf(self.dyn_model_exp);
        let ax_avail_tires = if radicand > 0.0 {
            ax_max_tires * radicand.powf(1.0 / self.dyn_model_exp)
        } else {
            0.0
        };
        let lim = if mode == Mode::AccelForw {
            interp1(vx_start, &self.m_v, &self.m_ax)
        } else {
            interp1(vx_start, &self.b_v, &self.b_ax)
        };
        let ax_avail_vehicle = if lim < ax_avail_tires {
            lim
        } else {
            ax_avail_tires
        };
        let ax_drag = -(vx_start * vx_start) * self.drag_coeff / self.m_veh;
        match mode {
            Mode::AccelForw => ax_avail_vehicle + ax_drag,
            Mode::DecelBackw => ax_avail_vehicle - ax_drag,
        }
    }
}

/// `calc_ax_poss` for one call, for tests and callers that want it directly.
#[allow(clippy::too_many_arguments)]
pub fn calc_ax_poss(
    vx_start: f64,
    radius: f64,
    ggv: &[[f64; 3]],
    mu: f64,
    dyn_model_exp: f64,
    drag_coeff: f64,
    m_veh: f64,
    b_ax_max_machines: &[[f64; 2]],
    ax_max_machines: &[[f64; 2]],
    backward: bool,
) -> f64 {
    let t = tables(
        GgSource::Ggv(ggv),
        ax_max_machines,
        b_ax_max_machines,
        drag_coeff,
        m_veh,
        dyn_model_exp,
    );
    t.ax_poss(
        vx_start,
        radius,
        0,
        mu,
        if backward {
            Mode::DecelBackw
        } else {
            Mode::AccelForw
        },
    )
}

fn tables(
    gg: GgSource<'_>,
    machines: &[[f64; 2]],
    brakes: &[[f64; 2]],
    drag_coeff: f64,
    m_veh: f64,
    dyn_model_exp: f64,
) -> Tables {
    let (gg_v, gg_ax, gg_ay, loc) = match gg {
        GgSource::Ggv(g) => (columns(g, 0), columns(g, 1), columns(g, 2), None),
        GgSource::LocGg(l) => (Vec::new(), Vec::new(), Vec::new(), Some(l.to_vec())),
    };
    Tables {
        gg_v,
        gg_ax,
        gg_ay,
        m_v: columns(machines, 0),
        m_ax: columns(machines, 1),
        b_v: columns(brakes, 0),
        b_ax: columns(brakes, 1),
        loc,
        drag_coeff,
        m_veh,
        dyn_model_exp,
    }
}

/// `__solver_fb_acc_profile`.
///
/// In `backwards` mode the original flips radii, el_lengths and mu but not `p_ggv`, so in `loc_gg` mode
/// the limits are read from the wrong end. Kept as is; see the report.
fn acc_profile(
    t: &Tables,
    v_max: f64,
    radii: &[f64],
    el_lengths: &[f64],
    mu: &[f64],
    vx_profile: &mut [f64],
    backwards: bool,
) -> Result<(), VelError> {
    let n = vx_profile.len();
    let flip = |v: &[f64]| -> Vec<f64> { v.iter().rev().copied().collect() };
    let (radii_mod, el_mod, mu_mod) = if backwards {
        vx_profile.reverse();
        (flip(radii), flip(el_lengths), flip(mu))
    } else {
        (radii.to_vec(), el_lengths.to_vec(), mu.to_vec())
    };
    let mode = if backwards {
        Mode::DecelBackw
    } else {
        Mode::AccelForw
    };

    // Start points of the acceleration phases.
    let acc_inds: Vec<usize> = (0..n.saturating_sub(1))
        .filter(|&i| vx_profile[i + 1] - vx_profile[i] > 0.0)
        .collect();
    let mut starts = Vec::new();
    for (k, &i) in acc_inds.iter().enumerate() {
        if k == 0 || i - acc_inds[k - 1] > 1 {
            starts.push(i);
        }
    }

    let sqrt_checked = |v: f64, at: usize| {
        if v < 0.0 {
            Err(VelError::NegativeRadicand(at))
        } else {
            Ok(v.sqrt())
        }
    };
    for (s, &start) in starts.iter().enumerate() {
        let next_start = starts.get(s + 1).copied();
        let mut i = start;
        while i < n - 1 {
            let vi = vx_profile[i];
            let ax_cur = t.ax_poss(vi, radii_mod[i], i, mu_mod[i], mode);
            let mut vx_next = sqrt_checked(vi * vi + 2.0 * ax_cur * el_mod[i], i)?;
            if backwards {
                let ax_next = t.ax_poss(vx_next, radii_mod[i + 1], i + 1, mu_mod[i + 1], mode);
                let vx_tmp = sqrt_checked(vi * vi + 2.0 * ax_next * el_mod[i], i)?;
                if vx_tmp < vx_next {
                    vx_next = vx_tmp;
                }
            }
            if vx_next < vx_profile[i + 1] {
                vx_profile[i + 1] = vx_next;
            }
            i += 1;
            if vx_next > v_max || next_start.is_some_and(|ns| i >= ns) {
                break;
            }
        }
    }
    if backwards {
        vx_profile.reverse();
    }
    Ok(())
}

/// `calc_vel_profile`.
pub fn calc_vel_profile(input: &VelInput<'_>) -> Result<Vec<f64>, VelError> {
    let n = input.kappa.len();
    if let Some(m) = input.mu {
        if m.len() != n {
            return Err(VelError::Input("kappa and mu must have the same length!"));
        }
    }
    if input.closed && n != input.el_lengths.len() {
        return Err(VelError::Input(
            "kappa and el_lengths must have the same length if closed!",
        ));
    }
    if !input.closed && n != input.el_lengths.len() + 1 {
        return Err(VelError::Input(
            "kappa must have the length of el_lengths + 1 if unclosed!",
        ));
    }
    if !input.closed && input.v_start.is_none() {
        return Err(VelError::Input(
            "v_start must be provided for the unclosed case!",
        ));
    }
    if let GgSource::LocGg(l) = input.gg {
        if l.len() != n {
            return Err(VelError::Input("Length of loc_gg and kappa must be equal!"));
        }
        if input.mu.is_some() {
            return Err(VelError::Input(
                "Either ggv and optionally mu OR loc_gg must be supplied, not both (or all) of them!",
            ));
        }
    }
    let m_last = input.ax_max_machines.last().map_or(f64::NAN, |r| r[0]);
    let v_max = match (input.v_max, input.gg) {
        (Some(v), GgSource::Ggv(g)) => {
            if g.last().is_none_or(|r| r[0] < v) {
                return Err(VelError::Input(
                    "ggv has to cover the entire velocity range of the car (i.e. >= v_max)!",
                ));
            }
            if m_last < v {
                return Err(VelError::Input(
                    "ax_max_machines has to cover the entire velocity range of the car (i.e. >= v_max)!",
                ));
            }
            v
        }
        (Some(v), GgSource::LocGg(_)) => {
            if m_last < v {
                return Err(VelError::Input(
                    "ax_max_machines has to cover the entire velocity range of the car (i.e. >= v_max)!",
                ));
            }
            v
        }
        (None, GgSource::Ggv(g)) => {
            let g_last = g.last().map_or(f64::NAN, |r| r[0]);
            if m_last < g_last {
                m_last
            } else {
                g_last
            }
        }
        (None, GgSource::LocGg(_)) => {
            return Err(VelError::Input("v_max must be supplied if ggv is None!"))
        }
    };
    let t = tables(
        input.gg,
        input.ax_max_machines,
        input.b_ax_max_machines,
        input.drag_coeff,
        input.m_veh,
        input.dyn_model_exp,
    );
    let radii: Vec<f64> = input
        .kappa
        .iter()
        .map(|&k| {
            if k != 0.0 {
                (1.0 / k).abs()
            } else {
                f64::INFINITY
            }
        })
        .collect();
    let mu: Vec<f64> = input.mu.map_or_else(|| vec![1.0; n], <[f64]>::to_vec);
    let mu_mean = input
        .mu
        .map_or(1.0, |m| m.iter().sum::<f64>() / m.len() as f64);

    let mut vx = if input.closed {
        solver_closed(&t, v_max, &radii, input.el_lengths, &mu, mu_mean)?
    } else {
        solver_unclosed(&t, v_max, &radii, input, &mu, mu_mean)?
    };
    if let Some(w) = input.filt_window {
        vx = conv_filt(&vx, w, input.closed).ok_or(VelError::Input(
            "Window width of moving average filter must be odd!",
        ))?;
    }
    Ok(vx)
}

fn initial_estimate(t: &Tables, radii: &[f64], mu_mean: f64) -> Vec<f64> {
    match &t.loc {
        None => {
            let ay_max_global = mu_mean * amin(&t.gg_ay);
            radii.iter().map(|r| (ay_max_global * r).sqrt()).collect()
        }
        Some(loc) => radii
            .iter()
            .zip(loc)
            .map(|(r, l)| (l[1] * r).sqrt())
            .collect(),
    }
}

fn solver_closed(
    t: &Tables,
    v_max: f64,
    radii: &[f64],
    el_lengths: &[f64],
    mu: &[f64],
    mu_mean: f64,
) -> Result<Vec<f64>, VelError> {
    let n = radii.len();
    let mut vx = initial_estimate(t, radii, mu_mean);
    if t.loc.is_none() {
        for _ in 0..100 {
            let ay = interp(&vx, &t.gg_v, &t.gg_ay);
            let next: Vec<f64> = (0..n).map(|i| (mu[i] * ay[i] * radii[i]).sqrt()).collect();
            let mut max_change = f64::NEG_INFINITY;
            for i in 0..n {
                // np.max propagates NaN (from inf / inf on a straight), and NaN never passes the test.
                let c = (next[i] / vx[i] - 1.0).abs();
                if c.is_nan() {
                    max_change = f64::NAN;
                    break;
                }
                if c > max_change {
                    max_change = c;
                }
            }
            vx = next;
            if max_change < 0.005 {
                break;
            }
        }
    }
    for v in &mut vx {
        if *v > v_max {
            *v = v_max;
        }
    }
    let double = |v: &[f64]| -> Vec<f64> { v.iter().chain(v).copied().collect() };
    let mut vx_d = double(&vx);
    let radii_d = double(radii);
    let el_d = double(el_lengths);
    let mu_d = double(mu);
    acc_profile(t, v_max, &radii_d, &el_d, &mu_d, &mut vx_d, false)?;
    let mut vx_d = double(&vx_d[n..]);
    acc_profile(t, v_max, &radii_d, &el_d, &mu_d, &mut vx_d, true)?;
    Ok(vx_d[n..].to_vec())
}

fn solver_unclosed(
    t: &Tables,
    v_max: f64,
    radii: &[f64],
    input: &VelInput<'_>,
    mu: &[f64],
    mu_mean: f64,
) -> Result<Vec<f64>, VelError> {
    let n = radii.len();
    let mut vx = initial_estimate(t, radii, mu_mean);
    if t.loc.is_none() {
        let ay = interp(&vx, &t.gg_v, &t.gg_ay);
        vx = (0..n).map(|i| (mu[i] * ay[i] * radii[i]).sqrt()).collect();
    }
    for v in &mut vx {
        if *v > v_max {
            *v = v_max;
        }
    }
    let v_start = input.v_start.map_or(0.0, |v| if v < 0.0 { 0.0 } else { v });
    if vx[0] > v_start {
        vx[0] = v_start;
    }
    acc_profile(t, v_max, radii, input.el_lengths, mu, &mut vx, false)?;
    if let Some(v_end) = input.v_end {
        let v_end = if v_end < 0.0 { 0.0 } else { v_end };
        if vx[n - 1] > v_end {
            vx[n - 1] = v_end;
        }
    }
    acc_profile(t, v_max, radii, input.el_lengths, mu, &mut vx, true)?;
    Ok(vx)
}

/// `tph.conv_filt`. `None` if `filt_window` is even.
pub fn conv_filt(signal: &[f64], filt_window: usize, closed: bool) -> Option<Vec<f64>> {
    if filt_window % 2 != 1 {
        return None;
    }
    let half = (filt_window - 1) / 2;
    let n = signal.len();
    let weight = 1.0 / filt_window as f64;
    if half == 0 {
        return Some(signal.to_vec());
    }
    if closed {
        let mut tmp = Vec::with_capacity(n + 2 * half);
        tmp.extend_from_slice(&signal[n - half..]);
        tmp.extend_from_slice(signal);
        tmp.extend_from_slice(&signal[..half]);
        Some(
            (0..n)
                .map(|i| tmp[i..=i + 2 * half].iter().map(|v| v * weight).sum())
                .collect(),
        )
    } else {
        let mut out = signal.to_vec();
        for i in half..n.saturating_sub(half) {
            out[i] = signal[i - half..=i + half].iter().map(|v| v * weight).sum();
        }
        Some(out)
    }
}
