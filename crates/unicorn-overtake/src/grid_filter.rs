//! `grid_filter.GridFilter`: occupancy lookup on an eroded map.

/// `nav_msgs/OccupancyGrid` reduced to what the filter reads.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OccupancyGrid {
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub width: usize,
    pub height: usize,
    /// `height` rows of `width` cells; 100 is occupied.
    pub data: Vec<i8>,
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum GridError {
    #[error("occupancy data has {got} cells, expected {expected}")]
    Size { got: usize, expected: usize },
}

/// Like the original, the first map received wins, and with no map every lookup is outside.
#[derive(Debug, Clone)]
pub struct GridFilter {
    kernel_size: usize,
    image: Option<Image>,
}

#[derive(Debug, Clone)]
struct Image {
    resolution: f64,
    origin: (f64, f64),
    width: usize,
    height: usize,
    free: Vec<bool>,
    eroded: Vec<bool>,
}

impl GridFilter {
    pub fn new(kernel_size: usize) -> Self {
        Self {
            kernel_size,
            image: None,
        }
    }

    /// `map_callback`. Ignored once a map is set.
    pub fn map_callback(&mut self, msg: &OccupancyGrid) -> Result<(), GridError> {
        if self.image.is_some() {
            return Ok(());
        }
        let expected = msg.width * msg.height;
        if msg.data.len() != expected {
            return Err(GridError::Size {
                got: msg.data.len(),
                expected,
            });
        }
        let free: Vec<bool> = msg.data.iter().map(|&v| v != 100).collect();
        let eroded = erode(&free, msg.width, msg.height, self.kernel_size);
        self.image = Some(Image {
            resolution: msg.resolution,
            origin: (msg.origin_x, msg.origin_y),
            width: msg.width,
            height: msg.height,
            free,
            eroded,
        });
        Ok(())
    }

    /// `set_erosion_kernel_size`.
    pub fn set_erosion_kernel_size(&mut self, size: usize) {
        self.kernel_size = size;
        if let Some(img) = &mut self.image {
            img.eroded = erode(&img.free, img.width, img.height, size);
        }
    }

    pub fn has_map(&self) -> bool {
        self.image.is_some()
    }

    /// The eroded image, in row order: true where free.
    pub fn eroded(&self) -> Option<&[bool]> {
        self.image.as_ref().map(|i| i.eroded.as_slice())
    }

    pub fn is_point_inside(&self, x: f64, y: f64) -> bool {
        let Some(img) = &self.image else { return false };
        // Python's int() truncates toward zero, as does `as`.
        let px = ((x - img.origin.0) / img.resolution) as i64;
        let py = ((y - img.origin.1) / img.resolution) as i64;
        if px < 0 || py < 0 || px >= img.width as i64 || py >= img.height as i64 {
            return false;
        }
        img.eroded[py as usize * img.width + px as usize]
    }
}

/// `cv2.erode` with a rectangular kernel and the default border: pixels past the image do not
/// erode. An even kernel uses OpenCV's default anchor `size / 2`.
fn erode(src: &[bool], w: usize, h: usize, k: usize) -> Vec<bool> {
    let k = k.max(1);
    let anchor = k / 2;
    let span = |c: usize, len: usize| (c.saturating_sub(k - 1 - anchor), (c + anchor).min(len - 1));
    let mut rows = vec![false; src.len()];
    for y in 0..h {
        for x in 0..w {
            let (a, b) = span(x, w);
            rows[y * w + x] = src[y * w + a..=y * w + b].iter().all(|&v| v);
        }
    }
    let mut out = vec![false; src.len()];
    for y in 0..h {
        let (a, b) = span(y, h);
        for x in 0..w {
            out[y * w + x] = (a..=b).all(|r| rows[r * w + x]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_map_is_outside() {
        assert!(!GridFilter::new(7).is_point_inside(0.0, 0.0));
    }

    #[test]
    fn erosion_grows_obstacles_but_not_from_the_border() {
        let mut data = vec![0i8; 49];
        data[24] = 100;
        let mut f = GridFilter::new(3);
        f.map_callback(&OccupancyGrid {
            resolution: 1.0,
            width: 7,
            height: 7,
            data,
            ..Default::default()
        })
        .unwrap();
        assert!(!f.is_point_inside(3.5, 3.5));
        assert!(!f.is_point_inside(2.5, 2.5));
        assert!(f.is_point_inside(1.5, 1.5));
        assert!(f.is_point_inside(0.5, 0.5));
        assert!(!f.is_point_inside(-0.5 - 1.0, 0.5));
    }
}
