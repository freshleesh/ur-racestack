//! Port of the `GlobalPlanner` node in `gb_optimizer/global_planner_node.py`, for the mode
//! `raceline_generator.launch.xml` starts: `create_map=false`, `create_global_path=true`.

use crate::config::{ConfigError, MapYaml, VehicleConfig};
use crate::contours::{find_contours_ccomp, Contour};
use crate::image_ops::{distance_transform_l2_5, morph_open, track_mask_from_centerline, Gray};
use crate::np::{amax, gradient, interp, py_round4_str};
use crate::optimizer::{
    import_track_warning, prep_track, trajectory_optimizer_with, CurvOptType, OptimizerError,
    Trajectory,
};
use crate::output::{Float64Msg, GlobalWaypointsFile, Marker, MarkerArray, StringMsg, WpntArray};
use crate::savgol::savgol3;
use crate::skeleton::skeletonize_lee;
use crate::tph::{self, TphError, Track, P2};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::time::Instant;
use unicorn_core::math::np_argmin;
use unicorn_core::Wpnt;

#[derive(Debug, thiserror::Error)]
pub enum PlanError {
    #[error(transparent)]
    Config(#[from] ConfigError),
    #[error("cannot read map image {0}: {1}")]
    Image(PathBuf, image::ImageError),
    /// `IOError("No closed contours")`. The node logs it and `compute_global_trajectory` returns False.
    #[error("No closed contours found! Check the edited image...")]
    NoClosedContours,
    /// `ValueError("Only invalid closed contour line lengths")`, also a False return in the node.
    #[error("Only invalid closed contour line lengths")]
    InvalidContourLengths,
    #[error("centerline of {0} points is too short for the savgol filter window")]
    CenterlineTooShort(usize),
    /// The watershed found nothing. The original fails here with an uncaught `max()` error.
    #[error("the centerline does not touch the track mask")]
    NoTrackMask,
    #[error(transparent)]
    Tph(#[from] TphError),
    #[error(transparent)]
    Optimizer(#[from] OptimizerError),
    #[error("enable_mintime=true needs the casadi/IPOPT optimizer, which is not ported")]
    MintimeNotPorted,
    #[error("create_map=true (live /map input) is not ported; only the saved-map path is")]
    CreateMapNotPorted,
    /// The original's `IOError("No closed contours found...")`, raised from its second `add_dist_to_cent`
    /// and caught by nothing. Once the watershed has failed, the node always ends here. Kept; see the report.
    #[error("No closed contours found... (second add_dist_to_cent after the watershed fallback)")]
    FallbackHasNoBounds,
    #[error("{0}: origin needs at least 2 values")]
    BadOrigin(PathBuf),
}

/// Node parameters. Names and defaults are those `GlobalPlanner.__init__` declares.
#[derive(Debug, Clone, Deserialize)]
#[serde(default)]
pub struct PlannerParams {
    pub racecar_version: String,
    pub rate: f64,
    pub test_on_car: bool,
    pub safety_width: f64,
    pub safety_width_sp: f64,
    pub occupancy_grid_threshold: i64,
    pub show_plots: bool,
    pub create_map: bool,
    pub create_global_path: bool,
    pub map: String,
    pub map_dir: String,
    pub reverse_mapping: bool,
    pub required_laps: i64,
    pub enable_mintime: bool,
    /// Skips the second IQP (`global_planner_node.py:633-647`), whose result nothing reads.
    pub fix_skip_second_iqp: bool,
    /// Makes the distance-transform fallback finish (`global_planner_node.py:640`) with widths taken at the
    /// right points (`:1120`).
    pub fix_watershed_fallback: bool,
    /// Removes the factor of two in the IQP objective (`trajectory_planning_helpers/opt_min_curv.py:199-206,308`).
    pub fix_tph_objective: bool,
    /// Size of the morphological opening applied to the map image (cells; the node hardcodes 9 = 0.45 m at 5 cm,
    /// which deletes narrow lanes). 0 = off (UNICORN's make_raceline on a hand-painted mask, 2026-12-09).
    pub opening: usize,
}

impl Default for PlannerParams {
    fn default() -> Self {
        Self {
            racecar_version: "NUC2".into(),
            rate: 20.0,
            test_on_car: false,
            safety_width: 0.8,
            safety_width_sp: 0.8,
            occupancy_grid_threshold: 50,
            show_plots: false,
            create_map: true,
            create_global_path: true,
            map: String::new(),
            map_dir: String::new(),
            reverse_mapping: false,
            required_laps: 1,
            enable_mintime: false,
            fix_skip_second_iqp: false,
            fix_watershed_fallback: false,
            fix_tph_objective: false,
            opening: 9,
        }
    }
}

impl PlannerParams {
    /// Parses `global_planner_params.yaml` over the defaults.
    pub fn from_ros_yaml(text: &str) -> Result<Self, serde_yaml::Error> {
        #[derive(Deserialize)]
        struct Inner {
            #[serde(rename = "ros__parameters")]
            params: PlannerParams,
        }
        #[derive(Deserialize)]
        struct Outer {
            global_planner: Inner,
        }
        Ok(serde_yaml::from_str::<Outer>(text)?.global_planner.params)
    }

    /// The overrides `raceline_generator.launch.xml` puts on top of the yaml. `racecar_version` is `SIM`
    /// when the launch argument `sim` is true and `CAR` otherwise.
    pub fn for_raceline_generator(
        mut self,
        map: &str,
        map_dir: &Path,
        sim: bool,
        reverse: bool,
    ) -> Self {
        self.racecar_version = if sim { "SIM" } else { "CAR" }.to_string();
        self.create_map = false;
        self.create_global_path = true;
        self.map = map.to_string();
        self.map_dir = map_dir.to_string_lossy().into_owned();
        self.reverse_mapping = reverse;
        self.show_plots = false;
        self.enable_mintime = false;
        self
    }

    pub fn map_editor(&self) -> bool {
        !(self.create_map && self.create_global_path)
    }
}

/// Wall time of each stage, in seconds, in pipeline order.
#[derive(Debug, Clone, Default, Serialize)]
pub struct StageTimes(pub Vec<(String, f64)>);

impl StageTimes {
    fn add(&mut self, name: &str, s: f64) {
        self.0.push((name.to_string(), s));
    }
}

/// Everything the node computes in one run, including intermediates the parity tests compare.
#[derive(Debug, Clone)]
pub struct PlanResult {
    pub file: GlobalWaypointsFile,
    pub est_lap_time_iqp: f64,
    pub est_lap_time_sp: f64,
    pub watershed: bool,
    pub stage_times: StageTimes,
    pub warnings: Vec<String>,
    pub bw: Gray,
    pub opening: Gray,
    pub skeleton: Gray,
    pub centerline: Vec<[i32; 2]>,
    pub centerline_smooth: Vec<P2>,
    pub bound_r_water: Option<Vec<P2>>,
    pub bound_l_water: Option<Vec<P2>>,
    pub cent_with_dist: Vec<Track>,
    pub prepared_reftrack: Vec<Track>,
    pub prepared_normvec: Vec<P2>,
    pub iqp: Trajectory,
    /// Empty with `fix_skip_second_iqp`.
    pub iqp_ot: Trajectory,
    pub sp: Trajectory,
}

/// `conv_psi`: moves psi = 0 from the y axis to the x axis.
pub fn conv_psi(psi: f64) -> f64 {
    let mut new_psi = psi + std::f64::consts::FRAC_PI_2;
    if new_psi > std::f64::consts::PI {
        new_psi -= 2.0 * std::f64::consts::PI;
    }
    new_psi
}

/// `compare_direction`.
pub fn compare_direction(alpha: f64, beta: f64) -> bool {
    let mut delta_theta = (alpha - beta).abs();
    if delta_theta > std::f64::consts::PI {
        delta_theta = 2.0 * std::f64::consts::PI - delta_theta;
    }
    delta_theta < std::f64::consts::FRAC_PI_2
}

/// `smooth_centerline`.
pub fn smooth_centerline(centerline: &[P2]) -> Result<Vec<P2>, PlanError> {
    let n = centerline.len();
    let filter_length = if n > 2000 {
        (n / 200) * 10 + 1
    } else if n > 1000 {
        81
    } else if n > 500 {
        41
    } else {
        21
    };
    let too_short = PlanError::CenterlineTooShort(n);
    let col = |pts: &[P2], c: usize| pts.iter().map(|p| p[c]).collect::<Vec<f64>>();
    let (sx, sy) = match (
        savgol3(&col(centerline, 0), filter_length),
        savgol3(&col(centerline, 1), filter_length),
    ) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(too_short),
    };
    let cen_len = n / 2;
    // numpy would raise a broadcast error on the slices below when the track is this short.
    if cen_len < filter_length || cen_len + filter_length > n {
        return Err(too_short);
    }
    let mut rotated = centerline[cen_len..].to_vec();
    rotated.extend_from_slice(&centerline[..cen_len]);
    let (s2x, s2y) = match (
        savgol3(&col(&rotated, 0), filter_length),
        savgol3(&col(&rotated, 1), filter_length),
    ) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(too_short),
    };
    let mut out: Vec<P2> = sx.iter().zip(&sy).map(|(x, y)| [*x, *y]).collect();
    for i in 0..filter_length {
        out[i] = [s2x[cen_len + i], s2y[cen_len + i]];
        out[n - filter_length + i] = [
            s2x[cen_len - filter_length + i],
            s2y[cen_len - filter_length + i],
        ];
    }
    Ok(out)
}

fn closed_contours(contours: Vec<Contour>) -> Vec<Vec<[i32; 2]>> {
    contours
        .into_iter()
        .filter(|c| !(c.first_child < 0 && c.parent < 0))
        .map(|c| c.points)
        .collect()
}

/// `extract_centerline`.
pub fn extract_centerline(
    skeleton: &Gray,
    cent_length: f64,
    map_resolution: f64,
    test_on_car: bool,
    map_editor: bool,
) -> Result<Vec<[i32; 2]>, PlanError> {
    let closed = closed_contours(find_contours_ccomp(skeleton));
    if closed.is_empty() {
        return Err(PlanError::NoClosedContours);
    }
    let mut best: Option<(f64, usize)> = None;
    for (i, cont) in closed.iter().enumerate() {
        let mut line_length = 0.0f64;
        for k in 0..cont.len() {
            let prev = cont[(k + cont.len() - 1) % cont.len()];
            let (dx, dy) = (
                f64::from(cont[k][0] - prev[0]),
                f64::from(cont[k][1] - prev[1]),
            );
            line_length += (dx * dx + dy * dy).sqrt();
        }
        line_length *= map_resolution;
        let mut value = f64::INFINITY;
        if test_on_car && (cent_length / line_length - 1.0).abs() < 0.15 {
            value = line_length;
        }
        if !test_on_car || map_editor {
            value = line_length;
        }
        // `min` plus `list.index` pick the first of equal values.
        if best.is_none_or(|(v, _)| value < v) {
            best = Some((value, i));
        }
    }
    match best {
        Some((v, i)) if v != f64::INFINITY => Ok(closed[i].clone()),
        _ => Err(PlanError::InvalidContourLengths),
    }
}

/// Right and left track bound, in meters.
pub type Bounds = (Vec<P2>, Vec<P2>);

/// `extract_track_bounds`. `Ok(None)` is the `IOError` branch: not exactly two closed contours.
pub fn extract_track_bounds(
    centerline: &[P2],
    filtered_bw: &Gray,
    resolution: f64,
    origin: [f64; 2],
) -> Result<Option<Bounds>, PlanError> {
    let mask = track_mask_from_centerline(filtered_bw, centerline);
    if !mask.data.iter().any(|&v| v != 0) {
        return Err(PlanError::NoTrackMask);
    }
    let closed = closed_contours(find_contours_ccomp(&mask));
    if closed.len() != 2 {
        return Ok(None);
    }
    let to_meter = |c: &[[i32; 2]]| -> Vec<P2> {
        c.iter()
            .map(|p| {
                [
                    f64::from(p[0]) * resolution + origin[0],
                    f64::from(p[1]) * resolution + origin[1],
                ]
            })
            .collect()
    };
    // max/min with key=len return the first of equal lengths.
    let long = if closed[1].len() > closed[0].len() {
        &closed[1]
    } else {
        &closed[0]
    };
    let short = if closed[1].len() < closed[0].len() {
        &closed[1]
    } else {
        &closed[0]
    };
    let bound_long = to_meter(long);
    let bound_short = to_meter(short);

    let cent: Vec<P2> = centerline
        .iter()
        .map(|p| [p[0] * resolution + origin[0], p[1] * resolution + origin[1]])
        .collect();
    let tx = gradient(&cent.iter().map(|p| p[0]).collect::<Vec<_>>());
    let ty = gradient(&cent.iter().map(|p| p[1]).collect::<Vec<_>>());
    let mut sum = 0.0;
    for p in &bound_long {
        let j = np_argmin(
            cent.iter()
                .map(|c| (c[0] - p[0]).powi(2) + (c[1] - p[1]).powi(2)),
        )
        .unwrap_or(0);
        let n = tx[j].hypot(ty[j]);
        if n >= 1e-9 {
            sum += (p[0] - cent[j][0]) * (-ty[j] / n) + (p[1] - cent[j][1]) * (tx[j] / n);
        }
    }
    let mean = sum / bound_long.len() as f64;
    Ok(Some(if mean > 0.0 {
        (bound_short, bound_long)
    } else {
        (bound_long, bound_short)
    }))
}

/// `dist_to_bounds`: minimum distance from each `(x, y)` to the bounds resampled at 0.1 m.
pub fn dist_to_bounds(points: &[P2], bound_r: &[P2], bound_l: &[P2]) -> (Vec<f64>, Vec<f64>) {
    let r = tph::interp_points(bound_r, 0.1);
    let l = tph::interp_points(bound_l, 0.1);
    let nearest = |p: &P2, b: &[P2]| {
        let mut best = f64::INFINITY;
        for q in b {
            let d = (q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1]);
            if d < best {
                best = d;
            }
        }
        best.sqrt()
    };
    (
        points.iter().map(|p| nearest(p, &r)).collect(),
        points.iter().map(|p| nearest(p, &l)).collect(),
    )
}

/// `create_wpnts_markers`.
pub fn create_wpnts_markers(
    traj: &[[f64; 7]],
    d_right: &[f64],
    d_left: &[f64],
    second_traj: bool,
) -> (Vec<Wpnt>, MarkerArray) {
    let vs: Vec<f64> = traj.iter().map(|r| r[5]).collect();
    let max_vx = amax(&vs);
    let mut wpnts = Vec::with_capacity(traj.len());
    let mut markers = Vec::with_capacity(traj.len());
    for (i, pnt) in traj.iter().enumerate() {
        wpnts.push(Wpnt {
            id: i as i32,
            s_m: pnt[0],
            d_m: 0.0,
            x_m: pnt[1],
            y_m: pnt[2],
            d_right: d_right[i],
            d_left: d_left[i],
            psi_rad: conv_psi(pnt[3]),
            kappa_radpm: pnt[4],
            vx_mps: pnt[5],
            ax_mps2: pnt[6],
        });
        markers.push(Marker::cylinder(
            i as i32,
            pnt[1],
            pnt[2],
            pnt[5] / max_vx,
            second_traj,
        ));
    }
    (wpnts, MarkerArray { markers })
}

/// `publish_track_bounds` with `reverse=False`, without the publish: right bound first, then left.
pub fn track_bounds_markers(bound_r: &[P2], bound_l: &[P2]) -> MarkerArray {
    let mut markers = Vec::with_capacity(bound_r.len() + bound_l.len());
    for p in bound_r {
        markers.push(Marker::sphere(
            markers.len() as i32,
            p[0],
            p[1],
            [0.5, 0.0, 0.5, 1.0],
        ));
    }
    for p in bound_l {
        markers.push(Marker::sphere(
            markers.len() as i32,
            p[0],
            p[1],
            [0.5, 1.0, 0.0, 1.0],
        ));
    }
    MarkerArray { markers }
}

/// The node, holding what `__init__` reads from disk.
#[derive(Debug, Clone)]
pub struct GlobalPlanner {
    pub params: PlannerParams,
    pub vehicle: VehicleConfig,
    pub map_resolution: f64,
    pub map_origin: [f64; 2],
    pub map_dir: PathBuf,
    /// `initial_position` once `global_plan_loop` has set it: `[0, 0, 0]` when planning from a saved map.
    pub initial_position: [f64; 3],
    /// Goes false for good after the first failed watershed, as in the node.
    pub watershed: bool,
}

impl GlobalPlanner {
    /// `input_path` is `stack_master/config/<racecar_version>`; `map_dir` holds `<map>.yaml` and `<map>.png`.
    pub fn new(
        params: PlannerParams,
        input_path: &Path,
        map_dir: &Path,
    ) -> Result<Self, PlanError> {
        if params.enable_mintime {
            return Err(PlanError::MintimeNotPorted);
        }
        if params.create_map {
            return Err(PlanError::CreateMapNotPorted);
        }
        let yaml_path = map_dir.join(format!("{}.yaml", params.map));
        let yaml = MapYaml::load(&yaml_path)?;
        if yaml.origin.len() < 2 {
            return Err(PlanError::BadOrigin(yaml_path));
        }
        Ok(Self {
            vehicle: VehicleConfig::load(input_path)?,
            map_resolution: yaml.resolution,
            map_origin: [yaml.origin[0], yaml.origin[1]],
            map_dir: map_dir.to_path_buf(),
            params,
            initial_position: [0.0, 0.0, 0.0],
            watershed: true,
        })
    }

    /// `global_plan_loop` in saved-map mode: one `compute_global_trajectory(cent_length=0.0)`.
    pub fn global_plan_loop(&mut self) -> Result<PlanResult, PlanError> {
        self.compute_global_trajectory(0.0)
    }

    /// `compute_global_trajectory`. The original's `False` returns are the error variants of `PlanError`.
    pub fn compute_global_trajectory(&mut self, cent_length: f64) -> Result<PlanResult, PlanError> {
        let mut times = StageTimes::default();
        let mut warnings = Vec::new();
        let res = self.map_resolution;
        let origin = self.map_origin;
        let total = Instant::now();

        let t = Instant::now();
        let img_path = self.map_dir.join(format!("{}.png", self.params.map));
        let bw =
            Gray::read_flipped(&img_path).map_err(|e| PlanError::Image(img_path.clone(), e))?;
        times.add("0_read_map", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let opening = if self.params.opening == 0 { bw.clone() } else { morph_open(&bw, self.params.opening) };
        times.add("1_opening", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let skeleton = skeletonize_lee(&opening);
        times.add("2_skeleton", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let centerline = extract_centerline(
            &skeleton,
            cent_length,
            res,
            self.params.test_on_car,
            self.params.map_editor(),
        )?;
        times.add("3_extract_centerline", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let cells: Vec<P2> = centerline
            .iter()
            .map(|p| [f64::from(p[0]), f64::from(p[1])])
            .collect();
        let mut centerline_smooth = smooth_centerline(&cells)?;
        times.add("4_smooth_centerline", t.elapsed().as_secs_f64());

        let cent_m: Vec<P2> = centerline_smooth
            .iter()
            .map(|p| [p[0] * res + origin[0], p[1] * res + origin[1]])
            .collect();
        let mut centerline_meter_int = tph::interp_points(&cent_m, 0.1);

        let init = self.initial_position;
        let min_dist_ind = np_argmin(
            centerline_meter_int
                .iter()
                .map(|p| ((p[0] - init[0]).powi(2) + (p[1] - init[1]).powi(2)).sqrt()),
        )
        .unwrap_or(0);
        let m = centerline_meter_int.len();
        let (cur, prev) = (
            centerline_meter_int[min_dist_ind],
            centerline_meter_int[(min_dist_ind + m - 1) % m],
        );
        let cent_direction = (cur[1] - prev[1]).atan2(cur[0] - prev[0]);
        if !compare_direction(cent_direction, init[2]) {
            centerline_smooth.reverse();
            centerline_meter_int.reverse();
        }
        if self.params.reverse_mapping {
            centerline_smooth.reverse();
            centerline_meter_int.reverse();
        }

        let t = Instant::now();
        let mut bounds = None;
        let mut dist_transform = None;
        if self.watershed {
            match extract_track_bounds(&centerline_smooth, &opening, res, origin)? {
                Some(b) => bounds = Some(b),
                None => {
                    warnings.push(
                        "More than two track bounds detected with watershed algorithm".to_string(),
                    );
                    self.watershed = false;
                    dist_transform = Some(distance_transform_l2_5(&opening));
                }
            }
        } else {
            dist_transform = Some(distance_transform_l2_5(&opening));
        }
        times.add("5_extract_track_bounds", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let cent_with_dist = match (&bounds, &dist_transform) {
            (Some((r, l)), _) => {
                let (dr, dl) = dist_to_bounds(&centerline_meter_int, r, l);
                (0..m)
                    .map(|i| {
                        [
                            centerline_meter_int[i][0],
                            centerline_meter_int[i][1],
                            dr[i],
                            dl[i],
                        ]
                    })
                    .collect()
            }
            (None, Some(dist)) if self.params.fix_watershed_fallback => {
                add_dist_at_points(&centerline_meter_int, dist, &opening, res, origin)
            }
            (None, Some(dist)) => add_dist_from_transform(
                &centerline_smooth,
                &centerline_meter_int,
                dist,
                &opening,
                res,
            ),
            (None, None) => {
                unreachable!("extract_track_bounds branch sets bounds or dist_transform")
            }
        };
        times.add("6_add_dist_to_cent", t.elapsed().as_secs_f64());
        let cent_with_dist: Vec<Track> = cent_with_dist;

        // Centerline waypoints: write_centerline, plus heading and curvature.
        let coords: Vec<P2> = cent_with_dist.iter().map(|p| [p[0], p[1]]).collect();
        let (psi_c, kappa_c) = tph::calc_head_curv_num_open(&coords, &vec![0.1; coords.len() - 1]);
        let mut centerline_markers = Vec::with_capacity(coords.len());
        let mut centerline_wpnts = Vec::with_capacity(coords.len());
        for (i, row) in cent_with_dist.iter().enumerate() {
            centerline_markers.push(Marker::sphere(
                i as i32,
                row[0],
                row[1],
                [0.0, 0.0, 1.0, 1.0],
            ));
            centerline_wpnts.push(Wpnt {
                id: i as i32,
                s_m: i as f64 * 0.1,
                x_m: row[0],
                y_m: row[1],
                d_right: row[2],
                d_left: row[3],
                psi_rad: psi_c[i] + std::f64::consts::FRAC_PI_2,
                kappa_radpm: kappa_c[i],
                ..Default::default()
            });
        }

        if let Some(w) = import_track_warning(&cent_with_dist, self.vehicle.veh_params.width) {
            warnings.push(w);
        }
        let t = Instant::now();
        let prepared = prep_track(&cent_with_dist, &self.vehicle)?;
        times.add("7_prep_track", t.elapsed().as_secs_f64());

        let t = Instant::now();
        let iqp = trajectory_optimizer_with(
            &prepared,
            &self.vehicle,
            CurvOptType::MincurvIqp,
            self.params.safety_width,
            self.params.fix_tph_objective,
        )?;
        times.add("8_trajectory_optimizer_iqp", t.elapsed().as_secs_f64());
        warnings.extend(iqp.warnings.iter().cloned());

        let mut map_info = String::new();
        let max_v = |tr: &Trajectory| amax(&tr.traj.iter().map(|r| r[5]).collect::<Vec<_>>());
        map_info += &format!(
            "IQP estimated lap time: {}s; ",
            py_round4_str(iqp.est_lap_time)
        );
        map_info += &format!("IQP maximum speed: {}m/s; ", py_round4_str(max_v(&iqp)));

        let (bound_r_iqp, bound_l_iqp) = match &bounds {
            Some((r, l)) => (r.clone(), l.clone()),
            None => (iqp.bound1.clone(), iqp.bound2.clone()),
        };
        let trackbounds_markers = track_bounds_markers(&bound_r_iqp, &bound_l_iqp);

        let t = Instant::now();
        let iqp_xy: Vec<P2> = iqp.traj.iter().map(|r| [r[1], r[2]]).collect();
        let (dr, dl) = dist_to_bounds(&iqp_xy, &bound_r_iqp, &bound_l_iqp);
        let (iqp_wpnts, iqp_markers) = create_wpnts_markers(&iqp.traj, &dr, &dl, false);
        times.add("8b_iqp_wpnts", t.elapsed().as_secs_f64());

        // Second IQP with the shortest-path safety width. The original feeds it to map_centerline_2.csv,
        // which nothing reads any more, and the shortest path below uses map_centerline. Its only remaining
        // effects are possible exceptions, so it still runs.
        let t = Instant::now();
        let iqp_ot = if self.params.fix_skip_second_iqp {
            Trajectory::default()
        } else {
            trajectory_optimizer_with(
                &prepared,
                &self.vehicle,
                CurvOptType::MincurvIqp,
                self.params.safety_width_sp,
                self.params.fix_tph_objective,
            )?
        };
        times.add("9_trajectory_optimizer_iqp_ot", t.elapsed().as_secs_f64());
        warnings.extend(iqp_ot.warnings.iter().cloned());
        if bounds.is_none() && !self.params.fix_watershed_fallback {
            return Err(PlanError::FallbackHasNoBounds);
        }

        let t = Instant::now();
        let sp = trajectory_optimizer_with(
            &prepared,
            &self.vehicle,
            CurvOptType::ShortestPath,
            self.params.safety_width_sp,
            self.params.fix_tph_objective,
        )?;
        times.add("10_trajectory_optimizer_sp", t.elapsed().as_secs_f64());
        warnings.extend(sp.warnings.iter().cloned());

        map_info += &format!(
            "SP estimated lap time: {}s; ",
            py_round4_str(sp.est_lap_time)
        );
        map_info += &format!("SP maximum speed: {}m/s; ", py_round4_str(max_v(&sp)));

        let (bound_r_sp, bound_l_sp) = match &bounds {
            Some((r, l)) => (r.clone(), l.clone()),
            None => (sp.bound1.clone(), sp.bound2.clone()),
        };
        let t = Instant::now();
        let sp_xy: Vec<P2> = sp.traj.iter().map(|r| [r[1], r[2]]).collect();
        let (dr, dl) = dist_to_bounds(&sp_xy, &bound_r_sp, &bound_l_sp);
        let (sp_wpnts, sp_markers) = create_wpnts_markers(&sp.traj, &dr, &dl, true);
        times.add("10b_sp_wpnts", t.elapsed().as_secs_f64());
        times.add("total_without_json", total.elapsed().as_secs_f64());

        let file = GlobalWaypointsFile {
            map_info_str: StringMsg { data: map_info },
            est_lap_time: Float64Msg {
                data: sp.est_lap_time,
            },
            centerline_markers: MarkerArray {
                markers: centerline_markers,
            },
            centerline_waypoints: WpntArray::new(centerline_wpnts),
            global_traj_markers_iqp: iqp_markers,
            global_traj_wpnts_iqp: WpntArray::new(iqp_wpnts),
            global_traj_markers_sp: sp_markers,
            global_traj_wpnts_sp: WpntArray::new(sp_wpnts),
            trackbounds_markers,
        };
        let (bound_r_water, bound_l_water) = match bounds {
            Some((r, l)) => (Some(r), Some(l)),
            None => (None, None),
        };
        Ok(PlanResult {
            file,
            est_lap_time_iqp: iqp.est_lap_time,
            est_lap_time_sp: sp.est_lap_time,
            watershed: self.watershed,
            stage_times: times,
            warnings,
            bw,
            opening,
            skeleton,
            centerline,
            centerline_smooth,
            bound_r_water,
            bound_l_water,
            cent_with_dist,
            prepared_reftrack: prepared.reftrack,
            prepared_normvec: prepared.normvec,
            iqp,
            iqp_ot,
            sp,
        })
    }
}

/// The `dist_transform` branch of `add_dist_to_cent`.
///
/// `dist_transform[...] * self.map_resolution` stays float32 under numpy 2 promotion rules. The original's
/// `np.interp` on index positions does not rescale when the lengths differ: it copies the first values
/// and then holds the last. Both are preserved; see the report.
pub fn add_dist_from_transform(
    centerline_smooth: &[P2],
    centerline_meter: &[P2],
    dist: &[f32],
    img: &Gray,
    resolution: f64,
) -> Vec<Track> {
    let res32 = resolution as f32;
    let width: Vec<f64> = centerline_smooth
        .iter()
        .map(|p| {
            let (x, y) = (p[0] as i64, p[1] as i64);
            let row = y.rem_euclid(img.h as i64) as usize;
            let col = x.rem_euclid(img.w as i64) as usize;
            f64::from(dist[row * img.w + col] * res32)
        })
        .collect();
    let width = if width.len() != centerline_meter.len() {
        let x: Vec<f64> = (0..centerline_meter.len()).map(|i| i as f64).collect();
        let xp: Vec<f64> = (0..width.len()).map(|i| i as f64).collect();
        interp(&x, &xp, &width)
    } else {
        width
    };
    centerline_meter
        .iter()
        .zip(&width)
        .map(|(p, w)| [p[0], p[1], *w, *w])
        .collect()
}

/// The `dist_transform` branch with `fix_watershed_fallback`: each point gets the distance at its own pixel,
/// rather than the value of whichever smoothed cell has the same array index.
pub fn add_dist_at_points(
    centerline_meter: &[P2],
    dist: &[f32],
    img: &Gray,
    resolution: f64,
    origin: [f64; 2],
) -> Vec<Track> {
    centerline_meter
        .iter()
        .map(|p| {
            let col =
                (((p[0] - origin[0]) / resolution) as i64).clamp(0, img.w as i64 - 1) as usize;
            let row =
                (((p[1] - origin[1]) / resolution) as i64).clamp(0, img.h as i64 - 1) as usize;
            let w = f64::from(dist[row * img.w + col] * resolution as f32);
            [p[0], p[1], w, w]
        })
        .collect()
}
