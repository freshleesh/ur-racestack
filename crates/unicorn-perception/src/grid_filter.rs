//! Erosion-based occupancy lookup (`libs/grid_filter`).
//!
//! The C++ class loads a PNG (`load_map_from_yaml`, used by `detect.cpp`). The Python class takes
//! an `OccupancyGrid` (`from_occupancy_grid`, used by the planners). The two differ in what counts
//! as free space; see the docs on each constructor.

use crate::PerceptionError;
use image::DynamicImage;
use serde::Deserialize;
use std::path::Path;

#[derive(Debug, Deserialize)]
struct MapYaml {
    resolution: f64,
    origin: Vec<f64>,
}

/// `cv::IMREAD_GRAYSCALE` for the formats map files use. Colour uses BT.601 weights with a
/// truncating shift, which matched cv2 5.0.0 on every pixel of the fixtures, not `image`'s
/// `into_luma8`, which uses Rec.709 and gives different greys.
pub(crate) fn imread_grayscale(path: &Path) -> Result<(Vec<u8>, usize, usize), PerceptionError> {
    let img = image::open(path).map_err(|source| PerceptionError::Image {
        path: path.display().to_string(),
        source,
    })?;
    let (w, h) = (img.width() as usize, img.height() as usize);
    let grey = |r: u8, g: u8, b: u8| -> u8 {
        ((r as u32 * 4899 + g as u32 * 9617 + b as u32 * 1868) >> 14) as u8
    };
    let data: Vec<u8> = match img {
        DynamicImage::ImageLuma8(i) => i.into_raw(),
        DynamicImage::ImageLumaA8(i) => i.pixels().map(|p| p.0[0]).collect(),
        DynamicImage::ImageLuma16(i) => i.pixels().map(|p| (p.0[0] >> 8) as u8).collect(),
        DynamicImage::ImageRgba8(i) => i.pixels().map(|p| grey(p.0[0], p.0[1], p.0[2])).collect(),
        other => other
            .to_rgb8()
            .pixels()
            .map(|p| grey(p.0[0], p.0[1], p.0[2]))
            .collect(),
    };
    Ok((data, w, h))
}

/// `static_cast<int>` for a coordinate: truncates toward zero. Non-finite or out-of-range values
/// give `None`. In C++ that cast is undefined behaviour, and on x86-64 it yields `INT_MIN`, which
/// the bounds check then rejects. `None` keeps that outcome, whereas `as i32` would map NaN to
/// pixel 0, which can be inside the map. Python's `int()` raises on NaN and infinity instead.
#[inline]
pub(crate) fn trunc_pixel(v: f64) -> Option<i32> {
    if v.is_finite() && v > i32::MIN as f64 - 1.0 && v < i32::MAX as f64 + 1.0 {
        Some(v as i32)
    } else {
        None
    }
}

/// `cv::erode` with a `k` x `k` rectangle, default anchor (`k / 2`), and the default border, which
/// never lowers the minimum. `img` and `out` are row-major.
pub(crate) fn erode_rect(img: &[u8], w: usize, h: usize, k: usize, out: &mut Vec<u8>) {
    out.clear();
    out.resize(w * h, 0);
    let anchor = k / 2;
    let mut rows = vec![0u8; w * h];
    for y in 0..h {
        let row = &img[y * w..(y + 1) * w];
        for x in 0..w {
            let lo = x.saturating_sub(anchor);
            let hi = (x + k - anchor).min(w);
            rows[y * w + x] = row[lo..hi].iter().copied().min().unwrap_or(u8::MAX);
        }
    }
    for y in 0..h {
        let lo = y.saturating_sub(anchor);
        let hi = (y + k - anchor).min(h);
        let dst = &mut out[y * w..(y + 1) * w];
        dst.fill(u8::MAX);
        for yy in lo..hi {
            for (d, &s) in dst.iter_mut().zip(&rows[yy * w..(yy + 1) * w]) {
                *d = (*d).min(s);
            }
        }
    }
}

/// Grid lookup: a point is inside when its eroded pixel equals 255.
#[derive(Debug, Clone)]
pub struct GridFilter {
    image: Vec<u8>,
    eroded: Vec<u8>,
    width: usize,
    height: usize,
    resolution: f64,
    origin: [f64; 2],
    kernel_size: usize,
}

impl GridFilter {
    /// `GridFilter::loadMapFromYAML` (C++): resolution and origin from the yaml, pixels from
    /// `image_path` flipped vertically so row 0 is the bottom of the image. Free space is exactly
    /// grey value 255. The erosion kernel starts at 3, as in the C++ constructor.
    pub fn load_map_from_yaml(
        yaml_path: impl AsRef<Path>,
        image_path: impl AsRef<Path>,
    ) -> Result<Self, PerceptionError> {
        let yaml_path = yaml_path.as_ref();
        let text = std::fs::read_to_string(yaml_path).map_err(|source| PerceptionError::Io {
            path: yaml_path.display().to_string(),
            source,
        })?;
        let meta: MapYaml =
            serde_yaml::from_str(&text).map_err(|source| PerceptionError::Yaml {
                path: yaml_path.display().to_string(),
                source,
            })?;
        if meta.origin.len() < 2 {
            return Err(PerceptionError::InvalidMap("origin needs x and y".into()));
        }
        let (grey, w, h) = imread_grayscale(image_path.as_ref())?;
        let mut flipped = Vec::with_capacity(grey.len());
        for row in grey.chunks_exact(w.max(1)).rev() {
            flipped.extend_from_slice(row);
        }
        Self::from_image(
            flipped,
            w,
            h,
            meta.resolution,
            [meta.origin[0], meta.origin[1]],
        )
    }

    /// Builds from a row-major image whose row 0 maps to world `origin[1]`.
    pub fn from_image(
        image: Vec<u8>,
        width: usize,
        height: usize,
        resolution: f64,
        origin: [f64; 2],
    ) -> Result<Self, PerceptionError> {
        if width == 0 || height == 0 || image.len() != width * height {
            return Err(PerceptionError::InvalidMap(format!(
                "{} pixels for a {width}x{height} map",
                image.len()
            )));
        }
        let mut filter = Self {
            image,
            eroded: Vec::new(),
            width,
            height,
            resolution,
            origin,
            kernel_size: 3,
        };
        filter.update_image();
        Ok(filter)
    }

    /// `GridFilter.map_callback` (Python): `OccupancyGrid` data, where 100 is occupied and every
    /// other value, including unknown (-1), counts as free.
    pub fn from_occupancy_grid(
        data: &[i8],
        width: usize,
        height: usize,
        resolution: f64,
        origin: [f64; 2],
    ) -> Result<Self, PerceptionError> {
        let image = data
            .iter()
            .map(|&v| if v == 100 { 0 } else { 255 })
            .collect();
        Self::from_image(image, width, height, resolution, origin)
    }

    /// `setErosionKernelSize`. Values below 1 become 1, as in the C++ guard.
    pub fn set_erosion_kernel_size(&mut self, pix: i32) {
        self.kernel_size = pix.max(1) as usize;
        self.update_image();
    }

    fn update_image(&mut self) {
        let mut out = std::mem::take(&mut self.eroded);
        erode_rect(
            &self.image,
            self.width,
            self.height,
            self.kernel_size,
            &mut out,
        );
        self.eroded = out;
    }

    /// `pixelPoint` / `world_to_pixel`; truncates toward zero, so `(-res, 0)` lands on pixel 0.
    #[inline]
    pub fn world_to_pixel(&self, x: f64, y: f64) -> Option<(i32, i32)> {
        Some((
            trunc_pixel((x - self.origin[0]) / self.resolution)?,
            trunc_pixel((y - self.origin[1]) / self.resolution)?,
        ))
    }

    /// `isPointInside` / `is_point_inside`. `false` outside the image and for non-finite input.
    #[inline]
    pub fn is_point_inside(&self, x: f64, y: f64) -> bool {
        let Some((px, py)) = self.world_to_pixel(x, y) else {
            return false;
        };
        if px < 0 || py < 0 || px as usize >= self.width || py as usize >= self.height {
            return false;
        }
        self.eroded[py as usize * self.width + px as usize] == 255
    }

    pub fn eroded_image(&self) -> &[u8] {
        &self.eroded
    }

    pub fn dimensions(&self) -> (usize, usize) {
        (self.width, self.height)
    }
}
