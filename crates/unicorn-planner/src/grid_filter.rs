//! `grid_filter/grid_filter.py`: occupancy lookup on an eroded free-space image.

use crate::error::PlannerError;
use crate::np::py_int;

/// `nav_msgs/OccupancyGrid` reduced to what the filter reads.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OccupancyGrid {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub data: Vec<i8>,
}

#[derive(Debug, Clone)]
pub struct GridFilter {
    resolution: f64,
    origin: [f64; 2],
    width: usize,
    height: usize,
    /// 255 is free and 0 is occupied. As in the original, unknown (-1) counts as free.
    image: Option<Vec<u8>>,
    eroded: Option<Vec<u8>>,
    kernel_size: i64,
}

impl Default for GridFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl GridFilter {
    pub fn new() -> Self {
        Self {
            resolution: 0.0,
            origin: [0.0; 2],
            width: 0,
            height: 0,
            image: None,
            eroded: None,
            kernel_size: 3,
        }
    }

    /// Only the first map is used.
    pub fn map_callback(&mut self, msg: &OccupancyGrid) -> Result<(), PlannerError> {
        if self.image.is_some() {
            return Ok(());
        }
        if msg.data.len() != msg.width.saturating_mul(msg.height) {
            return Err(PlannerError::BadMap(format!(
                "{} cells for {}x{}",
                msg.data.len(),
                msg.width,
                msg.height
            )));
        }
        self.resolution = msg.resolution;
        self.origin = [msg.origin_x, msg.origin_y];
        self.width = msg.width;
        self.height = msg.height;
        self.image = Some(
            msg.data
                .iter()
                .map(|&v| if v == 100 { 0 } else { 255 })
                .collect(),
        );
        self.update_image()
    }

    pub fn set_erosion_kernel_size(&mut self, size: i64) -> Result<(), PlannerError> {
        self.kernel_size = size;
        self.update_image()
    }

    fn update_image(&mut self) -> Result<(), PlannerError> {
        let Some(image) = &self.image else {
            return Ok(());
        };
        if self.kernel_size < 1 {
            return Err(PlannerError::BadParameter(format!(
                "kernel_size {}",
                self.kernel_size
            )));
        }
        self.eroded = Some(erode_rect(
            image,
            self.width,
            self.height,
            self.kernel_size as usize,
        ));
        Ok(())
    }

    pub fn is_point_inside(&self, x: f64, y: f64) -> Result<bool, PlannerError> {
        let Some(eroded) = &self.eroded else {
            return Ok(false);
        };
        let px = py_int(
            (x - self.origin[0]) / self.resolution,
            "GridFilter.world_to_pixel",
        )?;
        let py = py_int(
            (y - self.origin[1]) / self.resolution,
            "GridFilter.world_to_pixel",
        )?;
        if px < 0 || py < 0 || px >= self.width as i64 || py >= self.height as i64 {
            return Ok(false);
        }
        Ok(eroded[py as usize * self.width + px as usize] == 255)
    }

    /// The eroded image (row-major, row 0 first), for comparison and debugging.
    pub fn eroded(&self) -> Option<&[u8]> {
        self.eroded.as_deref()
    }
}

/// `cv2.erode(image, getStructuringElement(MORPH_RECT, (k, k)))` for a 0/255 image: the anchor is
/// `k / 2`, and cells outside the image do not count as occupied (the default border value).
fn erode_rect(image: &[u8], width: usize, height: usize, k: usize) -> Vec<u8> {
    let before = k / 2;
    let after = k - 1 - before;
    let mut rows = vec![255u8; image.len()];
    for y in 0..height {
        erode_line(&image[y * width..(y + 1) * width], before, after, |x, v| {
            rows[y * width + x] = v
        });
    }
    let mut out = vec![255u8; image.len()];
    let mut column = vec![0u8; height];
    for x in 0..width {
        for y in 0..height {
            column[y] = rows[y * width + x];
        }
        erode_line(&column, before, after, |y, v| out[y * width + x] = v);
    }
    out
}

/// `out[i] = min(line[i - before ..= i + after])`, clipped to the line, using a running count.
fn erode_line(line: &[u8], before: usize, after: usize, mut set: impl FnMut(usize, u8)) {
    let n = line.len();
    let mut occupied = 0usize;
    let mut hi = 0usize;
    for i in 0..n {
        while hi < n && hi <= i + after {
            occupied += usize::from(line[hi] == 0);
            hi += 1;
        }
        if i > before {
            occupied -= usize::from(line[i - before - 1] == 0);
        }
        set(i, if occupied > 0 { 0 } else { 255 });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> OccupancyGrid {
        let mut data = vec![0i8; 25];
        data[12] = 100;
        OccupancyGrid {
            width: 5,
            height: 5,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            data,
        }
    }

    #[test]
    fn no_map_means_outside() {
        assert!(!GridFilter::new().is_point_inside(1.0, 1.0).unwrap());
    }

    #[test]
    fn erosion_grows_obstacles() {
        let mut f = GridFilter::new();
        f.map_callback(&grid()).unwrap();
        assert!(!f.is_point_inside(1.5, 1.5).unwrap());
        f.set_erosion_kernel_size(1).unwrap();
        assert!(f.is_point_inside(1.5, 1.5).unwrap());
        assert!(!f.is_point_inside(2.5, 2.5).unwrap());
        assert!(!f.is_point_inside(5.5, 1.5).unwrap());
    }

    #[test]
    fn bad_inputs_are_errors() {
        let mut f = GridFilter::new();
        let mut g = grid();
        g.width = 4;
        assert!(f.map_callback(&g).is_err());
        f.map_callback(&grid()).unwrap();
        assert!(f.set_erosion_kernel_size(0).is_err());
        assert!(f.is_point_inside(f64::NAN, 0.0).is_err());
    }
}
