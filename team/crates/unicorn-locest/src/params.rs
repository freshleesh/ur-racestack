//! Every estimator parameter, grouped by the stage that reads it. On the node each one is `est.<name>` with the
//! name in the `set` table below (the Python's names, so the launch files carry over) and can be changed live.

/// ① dead reckoning, and the start covariance.
#[derive(Debug, Clone)]
pub struct PredictParams {
    /// speed noise along the car [m/s / sqrt(s)]: sig_v0 + sig_vk |v|
    pub sig_v0: f64,
    pub sig_vk: f64,
    /// sideways noise: sig_lat0 + sig_latk |v|
    pub sig_lat0: f64,
    pub sig_latk: f64,
    /// yaw rate noise [rad/s / sqrt(s)]: sig_w0 + sig_wk |w|
    pub sig_w0: f64,
    pub sig_wk: f64,
    /// start covariance: position [m], yaw [deg]
    pub p0_pos: f64,
    pub p0_yaw: f64,
    /// wheel slip from the motor current (nuc14's fit): v / (1 + c0 + cp I⁺ + cn I⁻). Applied to whatever speed
    /// reaches the prediction (the LO speed when two_odo is 1).
    pub wheel_cur: bool,
    pub wheel_c0: f64,
    pub wheel_cp: f64,
    pub wheel_cn: f64,
}

/// ② which beams are used and when they were taken.
#[derive(Debug, Clone)]
pub struct ScanParams {
    pub min_range: f64,
    pub max_range: f64,
    /// every beam_step-th beam
    pub beam_step: usize,
    pub deskew: bool,
    /// false: dead reckoning only
    pub use_scan: bool,
    /// added to the scan stamp [s]
    pub scan_dt: f64,
}

/// The motion between two scans (③'s prior).
#[derive(Debug, Clone)]
pub struct OdoParams {
    /// speed source: 0 wheel, 1 the lidar odometry's own speed over its last 0.1 s, 2 that + the integrated forward
    /// acceleration, 3 an outside speed hint (e.g. the speed command)
    pub mode: i64,
    /// speed noise in modes 1-3 [m/s / sqrt(s)]
    pub pred_sig: f64,
    /// yaw rate noise [rad/s / sqrt(s)]: sig_w0 + sig_wk |w|
    pub sig_w0: f64,
    pub sig_wk: f64,
    /// mode 3: the hint only while |yaw rate| <= this [rad/s] (straights), else mode 1
    pub hint_wmax: f64,
    /// mode 1 launch assist (0 = off): below `launch_vmax` m/s of wheel speed, the speed is at least
    /// `launch_frac` x the wheel speed. From standstill the LO's own speed is ~0 and it lagged the car by ~4 cm a
    /// scan for 0.5 s at every launch (2026-12-23 test).
    pub launch_frac: f64,
    pub launch_vmax: f64,
    /// window [s] of the LO's own speed (mode 1): it is the start guess of the next ICP, and on a straight the ICP
    /// adds nothing along the track, so its noise feeds back (0.1 s = 4 scans: +-5 cm jumps, 2026-12-23)
    pub speed_window: f64,
}

/// ③ lidar odometry.
#[derive(Debug, Clone)]
pub struct LoParams {
    /// local map = the frames of the last sub_l metres driven (sub_l > 0), else of the last sub_t seconds
    pub sub_t: f64,
    pub sub_l: f64,
    /// the motion prior's weight: x / y, yaw
    pub prior_xy: f64,
    pub prior_yaw: f64,
    /// weight local-map points by flatness (else: use only points flatter than flat_tol)
    pub soft: bool,
    pub flat_tol: f64,
    /// local map voxel [m], neighbours for the normals
    pub vox: f64,
    pub knn: usize,
    /// scan points per ICP, ICP iterations
    pub npts: usize,
    pub iters: usize,
    /// gate [m]: max(gate_end, gate0 · gate_shrink^iteration)
    pub gate0: f64,
    pub gate_shrink: f64,
    pub gate_end: f64,
    /// Cauchy scale and point noise [m], effective number of points
    pub cauchy: f64,
    pub sig_pt: f64,
    pub n_eff: f64,
    /// with sub_l: a frame is kept only after moving this far [m] or turning this much [deg]
    pub min_move: f64,
    pub min_turn: f64,
}

/// ④ the local map onto the curves.
#[derive(Debug, Clone)]
pub struct CurveMatchParams {
    /// local map voxel [m] and points taken per frame
    pub vox: f64,
    pub pts_per_frame: usize,
    /// Gauss-Newton iterations; gate [m]: max(gate_end, gate0 · gate_shrink^iteration)
    pub iters: usize,
    pub gate0: f64,
    pub gate_shrink: f64,
    pub gate_end: f64,
    /// Cauchy scale [m]
    pub cauchy: f64,
    /// incidence: points on a face seen at cos < cos_min are not used, full weight from cos_full
    pub cos_min: f64,
    pub cos_full: f64,
    /// weight · (range / 2 m)^range_weight
    pub range_weight: f64,
    /// the whole match counts as n_eff points of sig_scan noise
    pub n_eff: f64,
    pub sig_scan: f64,
    /// max step per iteration: x / y [m], yaw [rad]
    pub max_step_xy: f64,
    pub max_step_yaw: f64,
    /// fewer points used: no measurement
    pub min_used: usize,
}

/// ⑤ T = map <- O.
#[derive(Debug, Clone)]
pub struct MapFilterParams {
    /// match every n-th scan
    pub every: usize,
    /// random walk of T: x / y [m / sqrt(s)], yaw [deg / sqrt(s)]
    pub q_xy: f64,
    pub q_yaw: f64,
    /// the curve map's own error, added to each measurement: x / y [m], yaw [deg]
    pub map_xy: f64,
    pub map_yaw: f64,
    /// map error correlation time [s] (0: independent per measurement)
    pub map_tau: f64,
    /// Recovery (2026-12-23, 0 = off): after `reloc_scans` scans in a row with a map fit below `reloc_fit`, search T
    /// over +-`reloc_yaw` deg (step `reloc_yaw_step`) about the car and +-`reloc_xy` m (step `reloc_xy_step`), take the
    /// best fit if it beats the current one by `reloc_gain` and is at least 0.5, and restart P_T there. A heading
    /// error of 8-10 deg grew to 1-1.4 m for 6-12 s before (kick test on bag_1797993266).
    pub reloc_fit: f64,
    pub reloc_scans: usize,
    pub reloc_yaw: f64,
    pub reloc_yaw_step: f64,
    pub reloc_xy: f64,
    pub reloc_xy_step: f64,
    pub reloc_gain: f64,
}

#[derive(Debug, Clone)]
pub struct Params {
    pub predict: PredictParams,
    pub scan: ScanParams,
    pub odo: OdoParams,
    pub lo: LoParams,
    pub curve: CurveMatchParams,
    pub map: MapFilterParams,
}

impl Default for Params {
    /// What the car runs (nuc14, 2026-12): the node sets min_range 0.3 on top.
    fn default() -> Self {
        Self {
            predict: PredictParams { sig_v0: 0.03, sig_vk: 0.02, sig_lat0: 0.05, sig_latk: 0.03, sig_w0: 0.03, sig_wk: 0.03, p0_pos: 0.05, p0_yaw: 1.0, wheel_cur: true, wheel_c0: -0.038, wheel_cp: 0.0032, wheel_cn: 0.0034 },
            scan: ScanParams { min_range: 0.15, max_range: 12.0, beam_step: 4, deskew: true, use_scan: true, scan_dt: 0.0 },
            odo: OdoParams { mode: 1, pred_sig: 0.5, sig_w0: 0.012, sig_wk: 0.005, hint_wmax: 1e9, launch_frac: 0.0, launch_vmax: 3.0, speed_window: 0.1 },
            lo: LoParams {
                sub_t: 5.0,
                sub_l: 7.0,
                prior_xy: 0.1,
                prior_yaw: 1.0,
                soft: true,
                flat_tol: 0.01,
                vox: 0.04,
                knn: 6,
                npts: 400,
                iters: 10,
                gate0: 0.20,
                gate_shrink: 0.7,
                gate_end: 0.05,
                cauchy: 0.03,
                sig_pt: 0.03,
                n_eff: 40.0,
                min_move: 0.02,
                min_turn: 1.0,
            },
            curve: CurveMatchParams {
                vox: 0.05,
                pts_per_frame: 150,
                iters: 8,
                gate0: 0.30,
                gate_shrink: 0.6,
                gate_end: 0.10,
                cauchy: 0.03,
                cos_min: -0.10,
                cos_full: 0.30,
                range_weight: 1.0,
                n_eff: 80.0,
                sig_scan: 0.05,
                max_step_xy: 0.1,
                max_step_yaw: 0.05,
                min_used: 30,
            },
            map: MapFilterParams {
                every: 1,
                q_xy: 0.02,
                q_yaw: 0.5,
                map_xy: 0.01,
                map_yaw: 0.2,
                map_tau: 0.0,
                reloc_fit: 0.0,
                reloc_scans: 5,
                reloc_yaw: 15.0,
                reloc_yaw_step: 2.5,
                reloc_xy: 0.4,
                reloc_xy_step: 0.2,
                reloc_gain: 0.15,
            },
        }
    }
}

/// A parameter value from the node / command line.
#[derive(Debug, Clone, Copy)]
pub enum Val {
    F(f64),
    B(bool),
}

impl Val {
    fn f(self) -> f64 {
        match self {
            Val::F(x) => x,
            Val::B(b) => f64::from(u8::from(b)),
        }
    }

    fn b(self) -> bool {
        match self {
            Val::B(b) => b,
            Val::F(x) => x != 0.0,
        }
    }

    fn n(self) -> usize {
        (self.f() as usize).max(1)
    }
}

impl Params {
    /// Sets `est.<name>`. Err for unknown names (they would silently do nothing).
    pub fn set(&mut self, name: &str, v: Val) -> Result<(), String> {
        let (f, b, n) = (v.f(), v.b(), v.n());
        let (pr, sc, od, lo, cm, mp) = (&mut self.predict, &mut self.scan, &mut self.odo, &mut self.lo, &mut self.curve, &mut self.map);
        match name {
            // ① predict
            "sig_v0" => pr.sig_v0 = f,
            "sig_vk" => pr.sig_vk = f,
            "sig_lat0" => pr.sig_lat0 = f,
            "sig_latk" => pr.sig_latk = f,
            "sig_w0" => pr.sig_w0 = f,
            "sig_wk" => pr.sig_wk = f,
            "p0_pos" => pr.p0_pos = f,
            "p0_yaw" => pr.p0_yaw = f,
            "wheel_cur" => pr.wheel_cur = b,
            "wheel_c0" => pr.wheel_c0 = f,
            "wheel_cp" => pr.wheel_cp = f,
            "wheel_cn" => pr.wheel_cn = f,
            // ② scan
            "min_range" => sc.min_range = f,
            "max_range" => sc.max_range = f,
            "beam_step" => sc.beam_step = n,
            "deskew" => sc.deskew = b,
            "use_scan" => sc.use_scan = b,
            "scan_dt" => sc.scan_dt = f,
            // motion between scans
            "two_odo" => {
                let m = f as i64;
                if !(0..=3).contains(&m) {
                    return Err(format!("{name} {m}: 0 wheel, 1 lidar odometry, 2 lidar odometry + accelerometer, 3 speed hint"));
                }
                od.mode = m;
            }
            "two_pred_sig" => od.pred_sig = f,
            "odo_sig_w0" => od.sig_w0 = f,
            "odo_sig_wk" => od.sig_wk = f,
            "two_hint_wmax" => od.hint_wmax = f,
            "two_launch_frac" => od.launch_frac = f,
            "two_launch_vmax" => od.launch_vmax = f,
            "two_speed_window" => od.speed_window = f,
            // ③ lidar odometry
            "two_sub_T" | "two_sub_t" => lo.sub_t = f,
            "two_sub_L" | "two_sub_l" => lo.sub_l = f,
            "two_lo_ps" => lo.prior_xy = f,
            "two_lo_yaw_prior" => lo.prior_yaw = f,
            "two_lo_soft" => lo.soft = b,
            "lo_flat_tol" => lo.flat_tol = f,
            "lo_vox" => lo.vox = f,
            "lo_knn" => lo.knn = n,
            "lo_npts" => lo.npts = n,
            "lo_iters" => lo.iters = n,
            "lo_gate0" => lo.gate0 = f,
            "lo_gate_shrink" => lo.gate_shrink = f,
            "lo_gate_end" => lo.gate_end = f,
            "lo_cauchy" => lo.cauchy = f,
            "lo_sig_pt" => lo.sig_pt = f,
            "lo_n_eff" => lo.n_eff = f,
            "lo_min_move" => lo.min_move = f,
            "lo_min_turn" => lo.min_turn = f,
            // ④ curve match
            "two_vox" => cm.vox = f,
            "two_pts_per_frame" => cm.pts_per_frame = n,
            "gn_iters" => cm.iters = n,
            "gate0" => cm.gate0 = f,
            "gate_shrink" => cm.gate_shrink = f,
            "gate_end" => cm.gate_end = f,
            "cauchy" => cm.cauchy = f,
            "cos_min" => cm.cos_min = f,
            "cos_full" => cm.cos_full = f,
            "range_weight" => cm.range_weight = f,
            "n_eff" => cm.n_eff = f,
            "sig_scan" => cm.sig_scan = f,
            "two_max_step_xy" => cm.max_step_xy = f,
            "two_max_step_yaw" => cm.max_step_yaw = f,
            "two_min_used" => cm.min_used = f as usize,
            // ⑤ map filter
            "two_every" => mp.every = n,
            "two_q_xy" => mp.q_xy = f,
            "two_q_yaw" => mp.q_yaw = f,
            "two_map_xy" => mp.map_xy = f,
            "two_map_yaw" => mp.map_yaw = f,
            "two_map_tau" => mp.map_tau = f,
            "reloc_fit" => mp.reloc_fit = f,
            "reloc_scans" => mp.reloc_scans = n,
            "reloc_yaw" => mp.reloc_yaw = f,
            "reloc_yaw_step" => mp.reloc_yaw_step = f,
            "reloc_xy" => mp.reloc_xy = f,
            "reloc_xy_step" => mp.reloc_xy_step = f,
            "reloc_gain" => mp.reloc_gain = f,
            _ => return Err(format!("unknown estimator parameter {name}")),
        }
        Ok(())
    }
}
