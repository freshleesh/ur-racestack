//! Contour-based lookup (`libs/polygon_filter/src/polygon_filter.cpp`). Nothing in the stack
//! includes this library, and `detect.cpp` uses [`crate::GridFilter`] instead.
//!
//! The original tests a pixel against every external contour from `cv::findContours(RETR_CCOMP)`
//! with `cv::pointPolygonTest`. This port gets the same answer without tracing contours: a pixel
//! is outside every external contour exactly when it is background and 4-connected to the area
//! beyond the image, because contours bound 8-connected foreground and a 4-step between background
//! pixels cannot cross a contour edge. `tests/parity.rs` checks this against real OpenCV.

use crate::grid_filter::{erode_rect, imread_grayscale, trunc_pixel};
use crate::PerceptionError;
use std::path::Path;

#[derive(Debug, Clone)]
pub struct PolygonFilter {
    image: Vec<u8>,
    width: usize,
    height: usize,
    kernel_size: usize,
    /// Inside or on an external contour.
    filled: Vec<bool>,
}

impl PolygonFilter {
    /// `loadMapFromYAML`. The yaml's resolution and origin are not used, because the original
    /// reads the resolution into a shadowing local and never sets the origin
    /// (`polygon_filter.cpp:26-27`). The image is not flipped, unlike `GridFilter`. The
    /// `yaml_path` is still parsed so that a missing or bad file fails as it does in the original.
    pub fn load_map_from_yaml(
        yaml_path: impl AsRef<Path>,
        image_path: impl AsRef<Path>,
    ) -> Result<Self, PerceptionError> {
        let yaml_path = yaml_path.as_ref();
        let text = std::fs::read_to_string(yaml_path).map_err(|source| PerceptionError::Io {
            path: yaml_path.display().to_string(),
            source,
        })?;
        serde_yaml::from_str::<serde_yaml::Value>(&text).map_err(|source| {
            PerceptionError::Yaml {
                path: yaml_path.display().to_string(),
                source,
            }
        })?;
        let (grey, w, h) = imread_grayscale(image_path.as_ref())?;
        Self::from_image(grey, w, h)
    }

    pub fn from_image(
        image: Vec<u8>,
        width: usize,
        height: usize,
    ) -> Result<Self, PerceptionError> {
        if width == 0 || height == 0 || image.len() != width * height {
            return Err(PerceptionError::InvalidMap(format!(
                "{} pixels for a {width}x{height} map",
                image.len()
            )));
        }
        let mut filter = Self {
            image,
            width,
            height,
            kernel_size: 3,
            filled: Vec::new(),
        };
        filter.update_contours();
        Ok(filter)
    }

    pub fn set_erosion_kernel_size(&mut self, pix: i32) {
        self.kernel_size = pix.max(1) as usize;
        self.update_contours();
    }

    fn update_contours(&mut self) {
        let (w, h) = (self.width, self.height);
        let mut eroded = Vec::new();
        erode_rect(&self.image, w, h, self.kernel_size, &mut eroded);
        // Flood the background from the image border; whatever stays unreached is enclosed.
        let mut outside = vec![false; w * h];
        let mut stack: Vec<usize> = Vec::new();
        let mut seed = |i: usize, outside: &mut Vec<bool>| {
            if eroded[i] == 0 && !outside[i] {
                outside[i] = true;
                stack.push(i);
            }
        };
        for x in 0..w {
            seed(x, &mut outside);
            seed((h - 1) * w + x, &mut outside);
        }
        for y in 0..h {
            seed(y * w, &mut outside);
            seed(y * w + w - 1, &mut outside);
        }
        while let Some(i) = stack.pop() {
            let (x, y) = (i % w, i / w);
            let mut visit = |j: usize| {
                if eroded[j] == 0 && !outside[j] {
                    outside[j] = true;
                    stack.push(j);
                }
            };
            if x > 0 {
                visit(i - 1);
            }
            if x + 1 < w {
                visit(i + 1);
            }
            if y > 0 {
                visit(i - w);
            }
            if y + 1 < h {
                visit(i + w);
            }
        }
        self.filled = outside.iter().map(|&o| !o).collect();
    }

    /// `isPointInside`. Coordinates are effectively pixels: the original always divides by its
    /// default resolution 1.0 and subtracts its default origin (0, 0).
    pub fn is_point_inside(&self, x: f64, y: f64) -> bool {
        let (Some(px), Some(py)) = (trunc_pixel(x), trunc_pixel(y)) else {
            return false;
        };
        if px < 0 || py < 0 || px as usize >= self.width || py as usize >= self.height {
            return false;
        }
        self.filled[py as usize * self.width + px as usize]
    }
}
