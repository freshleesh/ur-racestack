//! `start_spline_node.py` (v1) and `start_spline_node_v2.py` (v2, the one `race.launch.xml` runs).

use crate::common::{
    converter_from, hermite_samples, samples_to_wpnts, unit_vector, wpnt_at, wpnt_spacing, GbMeta,
    PathSpeed,
};
use crate::error::PlannerError;
use crate::grid_filter::{GridFilter, OccupancyGrid};
use crate::np::{py_imod, s_to_index};
use crate::static_avoidance::np_round_index;
use unicorn_core::math::py_mod;
use unicorn_core::msgs::OtWpntArray;
use unicorn_core::{FrenetConverter, Wpnt};

/// Hard-coded in both `__init__`s.
const SPLINE_SCALE: f64 = 0.8;
const KERNEL_SIZE: i64 = 4;
const SPEED: PathSpeed = PathSpeed::Constant(2.0);

struct Base {
    start_target_m: f64,
    map: GridFilter,
    gb: Option<GbMeta>,
    converter: Option<FrenetConverter>,
    scaled: Vec<Wpnt>,
    cur_s: Option<f64>,
    pose: Option<[f64; 3]>,
}

struct Ready<'a> {
    gb: GbMeta,
    converter: &'a FrenetConverter,
    cur_s: f64,
    pose: [f64; 3],
    spacing: f64,
}

impl Base {
    fn new(start_target_m: f64) -> Result<Self, PlannerError> {
        let mut map = GridFilter::new();
        map.set_erosion_kernel_size(KERNEL_SIZE)?;
        Ok(Self {
            start_target_m,
            map,
            gb: None,
            converter: None,
            scaled: Vec::new(),
            cur_s: None,
            pose: None,
        })
    }

    fn on_global(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
        if self.gb.is_none() {
            self.gb = Some(GbMeta::from_wpnts(wpnts)?);
        }
        if self.converter.is_none() {
            self.converter = Some(converter_from(wpnts, true)?);
        }
        Ok(())
    }

    fn ready(&self) -> Result<Ready<'_>, PlannerError> {
        let cur_s = self
            .cur_s
            .ok_or(PlannerError::NotReady("/car_state/odom_frenet"))?;
        let pose = self.pose.ok_or(PlannerError::NotReady("/car_state/odom"))?;
        let gb = self.gb.ok_or(PlannerError::NotReady("/global_waypoints"))?;
        let converter = self
            .converter
            .as_ref()
            .ok_or(PlannerError::NotReady("/global_waypoints"))?;
        if self.scaled.is_empty() {
            return Err(PlannerError::NotReady("/global_waypoints_scaled"));
        }
        Ok(Ready {
            gb,
            converter,
            cur_s,
            pose,
            spacing: wpnt_spacing(&self.scaled)?,
        })
    }

    /// Spline through `points`, the raceline tail after `last_idx`, then `samples_to_wpnts`.
    fn finish(
        &self,
        r: &Ready<'_>,
        points: &[[f64; 2]],
        tangents: &[[f64; 2]],
        last_idx: i64,
        n_additional: i64,
    ) -> Result<Vec<Wpnt>, PlannerError> {
        let mut samples = hermite_samples(points, tangents, SPLINE_SCALE, r.spacing)?;
        samples.reserve(n_additional as usize);
        for i in 0..n_additional {
            let gi = py_imod(last_idx + i + 1, r.gb.max_idx, "xy_additional")?;
            let w = wpnt_at(&self.scaled, gi, "xy_additional")?;
            samples.push([w.x_m, w.y_m]);
        }
        Ok(samples_to_wpnts(
            &samples,
            r.converter,
            &self.map,
            &self.scaled,
            r.spacing,
            r.gb.max_idx,
            SPEED,
        )?
        .unwrap_or_default())
    }
}

macro_rules! start_callbacks {
    () => {
        pub fn on_map(&mut self, msg: &OccupancyGrid) -> Result<(), PlannerError> {
            self.base.map.map_callback(msg)
        }
        pub fn on_odom_frenet(&mut self, s: f64) {
            self.base.cur_s = Some(s);
        }
        pub fn on_odom(&mut self, x: f64, y: f64, yaw: f64) {
            self.base.pose = Some([x, y, yaw]);
        }
        pub fn on_global_waypoints(&mut self, wpnts: &[Wpnt]) -> Result<(), PlannerError> {
            self.base.on_global(wpnts)
        }
        pub fn on_global_waypoints_scaled(&mut self, wpnts: Vec<Wpnt>) {
            self.base.scaled = wpnts;
        }
        pub fn set_start_target_m(&mut self, v: f64) {
            self.base.start_target_m = v;
        }
    };
}

/// v1 splines from the car to a point `start_target_m` ahead on the raceline.
pub struct StartSplineV1 {
    base: Base,
}

impl StartSplineV1 {
    /// The original's default for `start_target_m` is 1.0.
    pub fn new(start_target_m: f64) -> Result<Self, PlannerError> {
        Ok(Self {
            base: Base::new(start_target_m)?,
        })
    }

    start_callbacks!();

    /// The 20 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<OtWpntArray, PlannerError> {
        let b = &self.base;
        let r = b.ready()?;
        let s = py_mod(r.cur_s + b.start_target_m, r.gb.max_s);
        let idx = np_round_index(s / r.spacing, r.gb.max_idx)?;
        let (x, y) = r.converter.get_cartesian(s, 0.0);
        let psi = wpnt_at(&b.scaled, idx, "gb_wpnts[s_idx]")?.psi_rad;
        let points = [[r.pose[0], r.pose[1]], [x, y]];
        let tangents = [unit_vector(r.pose[2]), unit_vector(psi)];
        let wpnts = b.finish(&r, &points, &tangents, idx, 80)?;
        Ok(OtWpntArray {
            stamp: now,
            wpnts,
            ..OtWpntArray::default()
        })
    }
}

/// v2 splines from the car through clicked poses, ending on the raceline near the last click.
pub struct StartSplineV2 {
    base: Base,
    clicked_points: Vec<[f64; 2]>,
    clicked_tangents: Vec<[f64; 2]>,
}

impl StartSplineV2 {
    pub fn new(start_target_m: f64) -> Result<Self, PlannerError> {
        Ok(Self {
            base: Base::new(start_target_m)?,
            clicked_points: Vec::new(),
            clicked_tangents: Vec::new(),
        })
    }

    start_callbacks!();

    /// `/move_base_simple/goal`.
    pub fn on_goal_pose(&mut self, x: f64, y: f64, yaw: f64) {
        self.clicked_points.push([x, y]);
        self.clicked_tangents.push(unit_vector(yaw));
    }

    /// `/save_start_traj`.
    pub fn on_save_start_traj(&mut self) {
        self.clicked_points.clear();
        self.clicked_tangents.clear();
    }

    /// The 20 Hz `loop`.
    pub fn step(&mut self, now: f64) -> Result<OtWpntArray, PlannerError> {
        let b = &self.base;
        let r = b.ready()?;
        let mut out = OtWpntArray {
            stamp: now,
            ..OtWpntArray::default()
        };
        let Some(&last) = self.clicked_points.last() else {
            return Ok(out);
        };
        let n = self.clicked_points.len();
        let mut points = Vec::with_capacity(n + 1);
        let mut tangents = Vec::with_capacity(n + 1);
        points.push([r.pose[0], r.pose[1]]);
        tangents.push(unit_vector(r.pose[2]));
        points.extend_from_slice(&self.clicked_points[..n - 1]);
        tangents.extend_from_slice(&self.clicked_tangents[..n - 1]);

        let (s, _) = r.converter.get_frenet(last[0], last[1]);
        let last_idx = s_to_index(s, r.spacing, r.gb.max_idx, "last_s_idx")?;
        let w = wpnt_at(&b.scaled, last_idx, "gb_wpnts[last_s_idx]")?;
        points.push([w.x_m, w.y_m]);
        tangents.push(unit_vector(w.psi_rad));
        out.wpnts = b.finish(&r, &points, &tangents, last_idx, 40)?;
        Ok(out)
    }
}
