//! `RaycastEngine` (`race_utils/raycaster/raycaster.py`) with the `rm` backend: scans for the
//! simulator, batched queries for the filter, and the overlay of opponents and obstacles.
//!
//! `scan_with_dynamics` adds boxes without touching the distance transform: per beam it takes
//! `min(static, ray vs box)`.

use crate::map::PfMapError;
use crate::range_lib::{Exec, RayMarching};
use serde::Deserialize;
use std::path::Path;

/// Axis-aligned square obstacle `[x, y, half_side]`.
pub type ObstacleSquare = [f64; 3];

/// Arguments of `scan`, excluding the pose.
#[derive(Debug, Clone, Copy)]
pub struct ScanRequest {
    pub num_beams: usize,
    pub fov: f64,
    /// `None` uses the engine's maximum range (`max_range or self.max_range_m`).
    pub max_range: Option<f64>,
    /// `None` keeps the clamped maximum on a miss; `Some(v)` writes `v` (NaN in the bridge).
    pub miss: Option<f64>,
}

#[derive(Debug, Deserialize)]
struct MapYaml {
    image: String,
    resolution: f64,
    origin: Vec<f64>,
}

/// Bottom-origin occupancy from `RaycastEngine.load_map_yaml`.
#[derive(Debug, Clone)]
pub struct LoadedMap {
    pub occupied: Vec<bool>,
    pub rows: usize,
    pub cols: usize,
    pub resolution: f64,
    pub origin: (f64, f64),
}

/// `RaycastEngine.load_map_yaml`: grey value `<= 128` is occupied, row 0 at the bottom.
pub fn load_map_yaml(path: impl AsRef<Path>) -> Result<LoadedMap, PfMapError> {
    let path = path.as_ref();
    let text = std::fs::read_to_string(path).map_err(|source| PfMapError::Io {
        path: path.to_owned(),
        source,
    })?;
    let meta: MapYaml = serde_yaml::from_str(&text).map_err(|source| PfMapError::Yaml {
        path: path.to_owned(),
        source,
    })?;
    if meta.origin.len() < 2 {
        return Err(PfMapError::BadOrigin);
    }
    let img_path = path.with_file_name(&meta.image);
    let img = image::open(&img_path)
        .map_err(|source| PfMapError::Image {
            path: img_path.clone(),
            source,
        })?
        .into_luma8();
    let (cols, rows) = (img.width() as usize, img.height() as usize);
    let mut occupied = vec![false; rows * cols];
    for (x, y, p) in img.enumerate_pixels() {
        occupied[(rows - 1 - y as usize) * cols + x as usize] = p.0[0] <= 128;
    }
    Ok(LoadedMap {
        occupied,
        rows,
        cols,
        resolution: meta.resolution,
        origin: (meta.origin[0], meta.origin[1]),
    })
}

/// `np.linspace(-fov / 2, fov / 2, n)[i]`.
#[inline]
fn beam_angle(i: usize, n: usize, fov: f64) -> f64 {
    let start = -fov / 2.0;
    let stop = fov / 2.0;
    if n <= 1 {
        return start;
    }
    if i == n - 1 {
        return stop;
    }
    start + i as f64 * ((stop - start) / (n - 1) as f64)
}

#[derive(Debug, Clone)]
pub struct RaycastEngine {
    pub max_range_m: f64,
    rm: RayMarching,
    resolution: f64,
    origin: (f64, f64),
    rows: usize,
    cols: usize,
    queries: Vec<[f32; 3]>,
    out: Vec<f32>,
}

impl RaycastEngine {
    /// `RaycastEngine('rm', max_range_m).set_map(occupancy, resolution, origin_xy)`.
    pub fn new(map: &LoadedMap, max_range_m: f64) -> Result<Self, PfMapError> {
        let mrpx = (max_range_m / map.resolution) as f32;
        let rm = RayMarching::from_occupancy(
            &map.occupied,
            map.rows,
            map.cols,
            map.resolution as f32,
            (map.origin.0 as f32, map.origin.1 as f32, 0.0),
            mrpx,
        )?;
        Ok(Self {
            max_range_m,
            rm,
            resolution: map.resolution,
            origin: map.origin,
            rows: map.rows,
            cols: map.cols,
            queries: Vec::new(),
            out: Vec::new(),
        })
    }

    pub fn resolution(&self) -> f64 {
        self.resolution
    }
    pub fn origin(&self) -> (f64, f64) {
        self.origin
    }
    pub fn shape(&self) -> (usize, usize) {
        (self.rows, self.cols)
    }
    pub fn ray_marching(&self) -> &RayMarching {
        &self.rm
    }

    fn cast(&mut self, pose: [f64; 3], num_beams: usize, fov: f64) {
        self.queries.clear();
        for i in 0..num_beams {
            let phi = pose[2] + beam_angle(i, num_beams, fov);
            self.queries
                .push([pose[0] as f32, pose[1] as f32, phi as f32]);
        }
        self.out.resize(num_beams, 0.0);
        self.rm
            .calc_range_many(&self.queries, &mut self.out, &Exec::Serial);
    }

    /// `scan`: ranges in `out`. The clamp and the miss test run in `f32`, as NumPy does for an
    /// `f32` array and a Python float.
    pub fn scan_into(&mut self, pose: [f64; 3], req: &ScanRequest, out: &mut Vec<f64>) {
        let mr = positive_or(req.max_range, self.max_range_m);
        self.cast(pose, req.num_beams, req.fov);
        out.clear();
        let mr32 = mr as f32;
        let thresh = (mr - 1e-3) as f32;
        out.extend(self.out.iter().map(|&r| {
            let v = if r > mr32 { mr32 } else { r };
            match req.miss {
                Some(m) if v >= thresh => m as f32 as f64,
                _ => v as f64,
            }
        }));
    }

    /// `calc_range_repeat_angles`: `out` holds `particles.len() * angles.len()` metres.
    pub fn calc_range_repeat_angles(
        &self,
        particles: &[[f32; 3]],
        angles: &[f32],
        out: &mut [f32],
        exec: &Exec,
    ) {
        self.rm
            .calc_range_repeat_angles(particles, angles, out, exec);
    }

    /// `scan_with_dynamics`. `opp_size` defaults to `(0.58, 0.31)` in the original.
    pub fn scan_with_dynamics_into(
        &mut self,
        pose: [f64; 3],
        req: &ScanRequest,
        opp_poses: &[[f64; 3]],
        opp_size: (f64, f64),
        obstacles: &[ObstacleSquare],
        out: &mut Vec<f64>,
    ) {
        self.scan_with_boxes_into(pose, req, opp_poses, opp_size, obstacles, &[], out);
    }

    /// [`Self::scan_with_dynamics_into`] plus boxes of their own size, `(pose, length, width)`.
    #[allow(clippy::too_many_arguments)] // The original's arguments plus the extra boxes.
    pub fn scan_with_boxes_into(
        &mut self,
        pose: [f64; 3],
        req: &ScanRequest,
        opp_poses: &[[f64; 3]],
        opp_size: (f64, f64),
        obstacles: &[ObstacleSquare],
        extra_boxes: &[([f64; 3], f64, f64)],
        out: &mut Vec<f64>,
    ) {
        let mr = positive_or(req.max_range, self.max_range_m);
        let raw = ScanRequest {
            max_range: Some(mr),
            miss: None,
            ..*req
        };
        self.scan_into(pose, &raw, out);
        let n = req.num_beams;
        let rays = beam_rays(pose[2], n, req.fov);
        for ob in obstacles {
            overlay_box(
                out,
                [ob[0], ob[1], 0.0],
                2.0 * ob[2],
                2.0 * ob[2],
                pose[0],
                pose[1],
                &rays,
            );
        }
        for op in opp_poses {
            overlay_box(out, *op, opp_size.0, opp_size.1, pose[0], pose[1], &rays);
        }
        for b in extra_boxes {
            overlay_box(out, b.0, b.1, b.2, pose[0], pose[1], &rays);
        }
        for r in out.iter_mut() {
            let v = r.min(mr);
            *r = match req.miss {
                Some(m) if v >= mr - 1e-3 => m,
                _ => v,
            };
        }
    }
}

/// `max_range or self.max_range_m`: zero and `None` fall back to the engine's value.
fn positive_or(v: Option<f64>, default: f64) -> f64 {
    match v {
        Some(x) if x != 0.0 => x,
        _ => default,
    }
}

/// Beam direction `(cos, sin)` for each beam.
pub fn beam_rays(yaw: f64, n: usize, fov: f64) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let (s, c) = (yaw + beam_angle(i, n, fov)).sin_cos();
            (c, s)
        })
        .collect()
}

/// Corners of a rotated box, in `RaycastEngine._vertices` order.
pub fn box_vertices(pose: [f64; 3], length: f64, width: f64) -> [[f64; 2]; 4] {
    let (s, c) = pose[2].sin_cos();
    let loc = [
        [length / 2.0, width / 2.0],
        [length / 2.0, -width / 2.0],
        [-length / 2.0, -width / 2.0],
        [-length / 2.0, width / 2.0],
    ];
    // loc @ [[c, s], [-s, c]] + pose
    let mut v = [[0.0; 2]; 4];
    for (out, l) in v.iter_mut().zip(loc) {
        out[0] = l[0] * c + l[1] * -s + pose[0];
        out[1] = l[0] * s + l[1] * c + pose[1];
    }
    v
}

/// Ray vs the four edges of a polygon, keeping the nearest hit per beam
/// (`_overlay_box` in `raycaster.py` and `scan_overlay.py`).
pub fn overlay_polygon(
    scan: &mut [f64],
    verts: &[[f64; 2]; 4],
    px: f64,
    py: f64,
    rays: &[(f64, f64)],
) {
    for k in 0..4 {
        let a = verts[k];
        let b = verts[(k + 1) % 4];
        let e = [b[0] - a[0], b[1] - a[1]];
        let wx = a[0] - px;
        let wy = a[1] - py;
        for (r, &(dx, dy)) in scan.iter_mut().zip(rays) {
            let det = e[0] * dy - e[1] * dx;
            if det.abs() <= 1e-12 {
                continue;
            }
            let t = (e[0] * wy - e[1] * wx) / det;
            let u = (dx * wy - dy * wx) / det;
            // `t < scan` is false for NaN, so a NaN beam keeps its value, as with np.where.
            if t > 0.0 && (0.0..=1.0).contains(&u) && t < *r {
                *r = t;
            }
        }
    }
}

/// `RaycastEngine._overlay_box`.
pub fn overlay_box(
    scan: &mut [f64],
    box_pose: [f64; 3],
    length: f64,
    width: f64,
    px: f64,
    py: f64,
    rays: &[(f64, f64)],
) {
    let v = box_vertices(box_pose, length, width);
    overlay_polygon(scan, &v, px, py, rays);
}
