//! `range_libc` ray marching (`includes/RangeLib.h`: `DistanceTransform`, `RangeMethod`,
//! `RayMarching`). Arithmetic stays in `f32`, as in the C++, so that ranges match.
//!
//! The axes follow the C++ binding: `x` indexes grid rows and `y` columns, and the world to grid
//! conversion swaps them and maps `theta` to `-theta - 3*pi/2`. Queries still come out right
//! because `cos(-t - 3pi/2) = sin(t)` and `sin(-t - 3pi/2) = cos(t)`.

use crate::map::{OccupancyGrid, PfMapError};
use rayon::prelude::*;
use rayon::ThreadPool;
use unicorn_sim::map::distance_transform;

const DIST_THRESHOLD: f32 = 0.0;
const STEP_COEFF: f32 = 0.999;

/// How batched queries are run. Results are the same either way.
pub enum Exec {
    Serial,
    Pool(ThreadPool),
}

impl Exec {
    /// `threads <= 1` selects serial execution.
    pub fn with_threads(threads: usize) -> Result<Self, rayon::ThreadPoolBuildError> {
        if threads <= 1 {
            return Ok(Self::Serial);
        }
        Ok(Self::Pool(
            rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()?,
        ))
    }
}

impl std::fmt::Debug for Exec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Serial => write!(f, "Serial"),
            Self::Pool(p) => write!(f, "Pool({})", p.current_num_threads()),
        }
    }
}

/// `(sin, cos)` of a fixed list of beam angles.
#[derive(Debug, Clone, Default)]
pub struct AngleTable {
    sin_cos: Vec<(f32, f32)>,
}

impl AngleTable {
    pub fn new(angles: &[f32]) -> Self {
        Self {
            sin_cos: angles.iter().map(|a| a.sin_cos()).collect(),
        }
    }
}

/// World to grid transform as stored in `OMap`.
#[derive(Debug, Clone, Copy)]
struct World {
    scale: f32,
    inv_scale: f32,
    origin_x: f32,
    origin_y: f32,
    sin_angle: f32,
    cos_angle: f32,
    rotation_const: f32,
}

impl World {
    fn new(scale: f32, angle: f32, origin_x: f32, origin_y: f32) -> Self {
        Self {
            scale,
            // `float x = 1.0 / world_scale` and the rotation constant are evaluated in double.
            inv_scale: (1.0 / scale as f64) as f32,
            origin_x,
            origin_y,
            sin_angle: (angle as f64).sin() as f32,
            cos_angle: (angle as f64).cos() as f32,
            rotation_const: (-(angle as f64) - 3.0 * std::f64::consts::PI / 2.0) as f32,
        }
    }

    /// World `(x, y)` to `(row, col)` grid coordinates as `f32`.
    #[inline]
    fn grid_of(&self, x_world: f32, y_world: f32) -> (f32, f32) {
        let mut x = (x_world - self.origin_x) * self.inv_scale;
        let mut y = (y_world - self.origin_y) * self.inv_scale;
        let temp = x;
        x = self.cos_angle * x - self.sin_angle * y;
        y = self.sin_angle * temp + self.cos_angle * y;
        (y, x)
    }
}

/// `RayMarching` with its distance transform and sensor model.
#[derive(Debug, Clone)]
pub struct RayMarching {
    cols: usize,
    rows_f: f32,
    cols_f: f32,
    /// Row-major distance to the nearest obstacle, in cells.
    dist: Vec<f32>,
    max_range: f32,
    world: World,
    sensor_model: Vec<f64>,
    sensor_width: usize,
}

impl RayMarching {
    /// `PyOMap(occ, resolution, origin_x, origin_y, origin_theta)` + `PyRayMarching(omap, max_range)`.
    /// `occ` is row-major with row 0 at world `y = origin_y`.
    pub fn from_occupancy(
        occ: &[bool],
        rows: usize,
        cols: usize,
        resolution: f32,
        origin: (f32, f32, f32),
        max_range_px: f32,
    ) -> Result<Self, PfMapError> {
        if occ.len() != rows * cols {
            return Err(PfMapError::BadSize {
                got: occ.len(),
                width: cols,
                height: rows,
            });
        }
        if !(resolution.is_finite() && resolution > 0.0) {
            return Err(PfMapError::BadResolution);
        }
        if !occ.iter().any(|&o| o) {
            return Err(PfMapError::NoObstacles);
        }
        let free: Vec<bool> = occ.iter().map(|&o| !o).collect();
        // f32 square root of an integer equals the f64 root rounded to f32: double rounding is
        // innocuous for sqrt when the wide format has at least 2p + 2 bits.
        let dist = distance_transform(&free, cols, rows, 1.0)
            .iter()
            .map(|&d| d as f32)
            .collect();
        Ok(Self {
            cols,
            rows_f: rows as f32,
            cols_f: cols as f32,
            dist,
            max_range: max_range_px,
            world: World::new(resolution, origin.2, origin.0, origin.1),
            sensor_model: Vec::new(),
            sensor_width: 0,
        })
    }

    /// `PyOMap(map_msg)` + `PyRayMarching`. Cells with `data > 10` are occupied, so unknown (-1)
    /// cells are transparent to rays, as in the C++ binding.
    pub fn from_grid(grid: &OccupancyGrid, max_range_px: f32) -> Result<Self, PfMapError> {
        let occ: Vec<bool> = grid.data.iter().map(|&v| v > 10).collect();
        let mut rm = Self::from_occupancy(
            &occ,
            grid.height,
            grid.width,
            grid.info.resolution as f32,
            (grid.info.origin_x as f32, grid.info.origin_y as f32, 0.0),
            max_range_px,
        )?;
        // The message constructor stores angle = -yaw; the array constructor stores origin_theta.
        rm.world = World::new(
            grid.info.resolution as f32,
            (-grid.info.origin_yaw) as f32,
            grid.info.origin_x as f32,
            grid.info.origin_y as f32,
        );
        Ok(rm)
    }

    pub fn max_range(&self) -> f32 {
        self.max_range
    }

    /// Grid-frame cast: `x` is the row coordinate, `y` the column coordinate; result in cells.
    #[inline]
    pub fn calc_range(&self, x: f32, y: f32, heading: f32) -> f32 {
        let (s, c) = heading.sin_cos();
        self.cast_dir(x, y, c, s)
    }

    /// The marching loop for a ray direction `(c, s)`, in grid axes.
    #[inline]
    fn cast_dir(&self, x: f32, y: f32, c: f32, s: f32) -> f32 {
        let mut t = 0.0f32;
        while t < self.max_range {
            let fx = x + c * t;
            let fy = y + s * t;
            // Same acceptance as `int px = fx; px < 0 || px >= width` with truncation toward
            // zero. NaN fails both comparisons, as (int)NaN = INT_MIN fails in the C++.
            if !(fx > -1.0 && fx < self.rows_f && fy > -1.0 && fy < self.cols_f) {
                return self.max_range;
            }
            let px = fx as usize;
            let py = fy as usize;
            let d = self.dist[px * self.cols + py];
            if d <= DIST_THRESHOLD {
                let xd = px as f32 - x;
                let yd = py as f32 - y;
                return (xd * xd + yd * yd).sqrt();
            }
            t += (d * STEP_COEFF).max(1.0);
        }
        self.max_range
    }

    /// World-frame cast returning metres (`numpy_calc_range` for one query).
    #[inline]
    pub fn calc_range_world(&self, q: [f32; 3]) -> f32 {
        let (gx, gy) = self.world.grid_of(q[0], q[1]);
        let theta = -q[2] + self.world.rotation_const;
        self.calc_range(gx, gy, theta) * self.world.scale
    }

    /// `numpy_calc_range`: `outs[i]` for query `ins[i]`.
    pub fn calc_range_many(&self, ins: &[[f32; 3]], outs: &mut [f32], exec: &Exec) {
        let one = |(o, q): (&mut f32, &[f32; 3])| *o = self.calc_range_world(*q);
        match exec {
            Exec::Serial => outs.iter_mut().zip(ins).for_each(one),
            Exec::Pool(pool) => pool.install(|| {
                outs.par_iter_mut()
                    .zip(ins.par_iter())
                    .with_min_len(256)
                    .for_each(one);
            }),
        }
    }

    /// `numpy_calc_range_angles`: `outs` holds `ins.len() * angles.len()` values.
    pub fn calc_range_repeat_angles(
        &self,
        ins: &[[f32; 3]],
        angles: &[f32],
        outs: &mut [f32],
        exec: &Exec,
    ) {
        if angles.is_empty() {
            return;
        }
        let one = |(row, q): (&mut [f32], &[f32; 3])| {
            let theta = -q[2] + self.world.rotation_const;
            let (gx, gy) = self.world.grid_of(q[0], q[1]);
            for (o, &a) in row.iter_mut().zip(angles) {
                *o = self.calc_range(gx, gy, theta - a) * self.world.scale;
            }
        };
        match exec {
            Exec::Serial => outs.chunks_exact_mut(angles.len()).zip(ins).for_each(one),
            Exec::Pool(pool) => pool.install(|| {
                outs.par_chunks_exact_mut(angles.len())
                    .zip(ins.par_iter())
                    .with_min_len(8)
                    .for_each(one);
            }),
        }
    }

    /// Same query as [`Self::calc_range_repeat_angles`], with the beam directions from the angle
    /// addition formula: two trigonometric calls per particle instead of two per ray. Directions
    /// differ from `cosf(theta - a)` by a few 1e-7, so a ray occasionally lands in the neighbouring
    /// cell; the report states how often and by how much.
    pub fn calc_range_repeat_angles_table(
        &self,
        ins: &[[f32; 3]],
        table: &AngleTable,
        outs: &mut [f32],
        exec: &Exec,
    ) {
        if table.sin_cos.is_empty() {
            return;
        }
        let one = |(row, q): (&mut [f32], &[f32; 3])| {
            let theta = -q[2] + self.world.rotation_const;
            let (st, ct) = theta.sin_cos();
            let (gx, gy) = self.world.grid_of(q[0], q[1]);
            for (o, &(sa, ca)) in row.iter_mut().zip(&table.sin_cos) {
                let c = ct * ca + st * sa;
                let s = st * ca - ct * sa;
                *o = self.cast_dir(gx, gy, c, s) * self.world.scale;
            }
        };
        match exec {
            Exec::Serial => outs
                .chunks_exact_mut(table.sin_cos.len())
                .zip(ins)
                .for_each(one),
            Exec::Pool(pool) => pool.install(|| {
                outs.par_chunks_exact_mut(table.sin_cos.len())
                    .zip(ins.par_iter())
                    .with_min_len(8)
                    .for_each(one);
            }),
        }
    }

    /// `set_sensor_model`. `table` is `width * width`, row-major. A malformed table is ignored
    /// with `false`, as the wrapper prints an error and returns.
    pub fn set_sensor_model(&mut self, table: &[f64], width: usize) -> bool {
        if table.len() != width * width || width == 0 {
            return false;
        }
        self.sensor_model = table.to_vec();
        self.sensor_width = width;
        true
    }

    /// Discretizes a range in cells. `f32::max`/`min` send NaN to the lower clamp, the same result
    /// the `-ffast-math` wrapper build produces (measured; see the report): NaN becomes index 0.
    #[inline]
    fn sensor_index(&self, v_cells: f32) -> usize {
        v_cells.max(0.0).min((self.sensor_width as f32) - 1.0) as usize
    }

    /// `eval_sensor_model`. `ranges` holds `outs.len() * obs.len()` values in metres.
    pub fn eval_sensor_model(
        &self,
        obs: &[f32],
        ranges: &[f32],
        outs: &mut [f64],
        post: impl Fn(f64) -> f64 + Sync,
        exec: &Exec,
        rows: &mut Vec<usize>,
    ) {
        if obs.is_empty() || self.sensor_width == 0 {
            return;
        }
        self.observed_rows(obs, rows);
        let rows: &[usize] = rows;
        let one = |(w, chunk): (&mut f64, &[f32])| {
            let mut weight = 1.0f64;
            for (&d, &row) in chunk.iter().zip(rows) {
                let di = self.sensor_index(d * self.world.inv_scale);
                weight *= self.sensor_model[row + di];
            }
            *w = post(weight);
        };
        match exec {
            Exec::Serial => outs
                .iter_mut()
                .zip(ranges.chunks_exact(obs.len()))
                .for_each(one),
            Exec::Pool(pool) => pool.install(|| {
                outs.par_iter_mut()
                    .zip(ranges.par_chunks_exact(obs.len()))
                    .with_min_len(64)
                    .for_each(one);
            }),
        }
    }

    fn observed_rows(&self, obs: &[f32], rows: &mut Vec<usize>) {
        rows.clear();
        rows.extend(
            obs.iter()
                .map(|&o| self.sensor_index(o * self.world.inv_scale) * self.sensor_width),
        );
    }

    /// `calc_range_repeat_angles_eval_sensor_model`: the cast and the lookup in one pass. The
    /// expected range stays in cells here, so it is not scaled to metres and back.
    #[allow(clippy::too_many_arguments)] // Mirrors the C++ signature plus two scratch arguments.
    pub fn calc_range_repeat_angles_eval_sensor_model(
        &self,
        ins: &[[f32; 3]],
        angles: &[f32],
        obs: &[f32],
        weights: &mut [f64],
        post: impl Fn(f64) -> f64 + Sync,
        exec: &Exec,
        rows: &mut Vec<usize>,
    ) {
        if self.sensor_width == 0 {
            return;
        }
        self.observed_rows(obs, rows);
        let rows: &[usize] = rows;
        let one = |(w, q): (&mut f64, &[f32; 3])| {
            let theta = -q[2] + self.world.rotation_const;
            let (gx, gy) = self.world.grid_of(q[0], q[1]);
            let mut weight = 1.0f64;
            for (&a, &row) in angles.iter().zip(rows) {
                let d = self.calc_range(gx, gy, theta - a);
                weight *= self.sensor_model[row + self.sensor_index(d)];
            }
            *w = post(weight);
        };
        match exec {
            Exec::Serial => weights.iter_mut().zip(ins).for_each(one),
            Exec::Pool(pool) => pool.install(|| {
                weights
                    .par_iter_mut()
                    .zip(ins.par_iter())
                    .with_min_len(8)
                    .for_each(one);
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square_room() -> RayMarching {
        let (r, c) = (50, 60);
        let mut occ = vec![false; r * c];
        for i in 0..r {
            occ[i * c] = true;
            occ[i * c + c - 1] = true;
        }
        for j in 0..c {
            occ[j] = true;
            occ[(r - 1) * c + j] = true;
        }
        RayMarching::from_occupancy(&occ, r, c, 0.05, (-1.0, -2.0, 0.0), 200.0).unwrap()
    }

    #[test]
    fn hits_the_wall() {
        let rm = square_room();
        // Facing +x from the centre of the room: last column is at x = -1 + 59 * 0.05 = 1.95.
        let r = rm.calc_range_world([0.5, -0.75, 0.0]);
        assert!((r - 1.45).abs() < 0.06, "{r}");
    }

    #[test]
    fn nan_query_returns_max_range() {
        let rm = square_room();
        assert_eq!(rm.calc_range_world([f32::NAN, 0.0, 0.0]), 200.0 * 0.05);
    }

    #[test]
    fn serial_and_pool_agree() {
        let rm = square_room();
        let ins: Vec<[f32; 3]> = (0..500).map(|i| [0.5, -0.75, i as f32 * 0.03]).collect();
        let angles = [-1.0f32, 0.0, 1.0];
        let mut a = vec![0.0; 1500];
        let mut b = vec![0.0; 1500];
        rm.calc_range_repeat_angles(&ins, &angles, &mut a, &Exec::Serial);
        rm.calc_range_repeat_angles(&ins, &angles, &mut b, &Exec::with_threads(4).unwrap());
        assert_eq!(a, b);
    }

    #[test]
    fn rejects_empty_map_and_bad_sizes() {
        assert!(
            RayMarching::from_occupancy(&[false; 4], 2, 2, 0.05, (0.0, 0.0, 0.0), 10.0).is_err()
        );
        assert!(
            RayMarching::from_occupancy(&[true; 3], 2, 2, 0.05, (0.0, 0.0, 0.0), 10.0).is_err()
        );
        assert!(RayMarching::from_occupancy(&[true; 4], 2, 2, 0.0, (0.0, 0.0, 0.0), 10.0).is_err());
    }
}
