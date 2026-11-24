//! Occupancy map loading and the exact Euclidean distance transform.

use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Debug, thiserror::Error)]
pub enum MapError {
    #[error("cannot read {path}: {source}")]
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("bad map yaml {path}: {source}")]
    Yaml {
        path: PathBuf,
        source: serde_yaml::Error,
    },
    #[error("cannot decode map image {path}: {source}")]
    Image {
        path: PathBuf,
        source: image::ImageError,
    },
    #[error("map has no obstacle cells, so the distance transform is undefined")]
    NoObstacles,
    #[error("map origin must be [x, y, theta]")]
    BadOrigin,
}

#[derive(Debug, Deserialize)]
struct MapYaml {
    image: Option<String>,
    resolution: f64,
    origin: Vec<f64>,
}

/// Binary map plus distance transform. Row 0 is the bottom image row (world +y up),
/// the same convention as `Image.FLIP_TOP_BOTTOM` in the original.
#[derive(Debug, Clone)]
pub struct GridMap {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub origin_theta: f64,
    pub orig_s: f64,
    pub orig_c: f64,
    /// `true` for free cells (grey value > 128).
    pub free: Vec<bool>,
    /// Distance in metres from each cell to the nearest obstacle cell.
    pub dt: Vec<f64>,
}

impl GridMap {
    /// Loads a ROS map yaml. `image_ext` overrides the image extension (the gym always
    /// derives the file name from the yaml stem); `None` uses the yaml's `image` field.
    pub fn load(yaml_path: impl AsRef<Path>, image_ext: Option<&str>) -> Result<Self, MapError> {
        let yaml_path = yaml_path.as_ref();
        let text = std::fs::read_to_string(yaml_path).map_err(|source| MapError::Io {
            path: yaml_path.to_owned(),
            source,
        })?;
        let meta: MapYaml = serde_yaml::from_str(&text).map_err(|source| MapError::Yaml {
            path: yaml_path.to_owned(),
            source,
        })?;
        let img_path = match (image_ext, &meta.image) {
            (Some(ext), _) => yaml_path.with_extension(ext.trim_start_matches('.')),
            (None, Some(name)) => yaml_path.with_file_name(name),
            (None, None) => yaml_path.with_extension("png"),
        };
        let img = image::open(&img_path)
            .map_err(|source| MapError::Image {
                path: img_path.clone(),
                source,
            })?
            .into_luma8();
        let (w, h) = (img.width() as usize, img.height() as usize);
        let mut grey = vec![0u8; w * h];
        for (x, y, p) in img.enumerate_pixels() {
            grey[(h - 1 - y as usize) * w + x as usize] = p.0[0];
        }
        if meta.origin.len() < 3 {
            return Err(MapError::BadOrigin);
        }
        Self::from_grey(
            &grey,
            w,
            h,
            meta.resolution,
            meta.origin[0],
            meta.origin[1],
            meta.origin[2],
        )
    }

    /// `grey` is row-major with row 0 at the bottom.
    pub fn from_grey(
        grey: &[u8],
        width: usize,
        height: usize,
        resolution: f64,
        origin_x: f64,
        origin_y: f64,
        origin_theta: f64,
    ) -> Result<Self, MapError> {
        let free: Vec<bool> = grey.iter().map(|&v| v > 128).collect();
        if free.iter().all(|&f| f) {
            return Err(MapError::NoObstacles);
        }
        let dt = distance_transform(&free, width, height, resolution);
        Ok(Self {
            width,
            height,
            resolution,
            origin_x,
            origin_y,
            origin_theta,
            orig_s: origin_theta.sin(),
            orig_c: origin_theta.cos(),
            free,
            dt,
        })
    }

    /// World point to cell indices; `None` outside the map.
    #[inline]
    pub fn world_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let xt = x - self.origin_x;
        let yt = y - self.origin_y;
        let xr = xt * self.orig_c + yt * self.orig_s;
        let yr = -xt * self.orig_s + yt * self.orig_c;
        if xr < 0.0
            || xr >= self.width as f64 * self.resolution
            || yr < 0.0
            || yr >= self.height as f64 * self.resolution
        {
            None
        } else {
            Some((
                (yr / self.resolution) as usize,
                (xr / self.resolution) as usize,
            ))
        }
    }

    /// Distance to the nearest obstacle. Outside the map this returns the value of the
    /// last cell: the original computes `dt[-1, -1]` there through Python's negative
    /// indexing, and scans depend on it.
    #[inline]
    pub fn distance_at(&self, x: f64, y: f64) -> f64 {
        match self.world_to_cell(x, y) {
            Some((r, c)) => self.dt[r * self.width + c],
            None => self.dt[self.width * self.height - 1],
        }
    }
}

/// Exact Euclidean distance transform (Felzenszwalb & Huttenlocher), in metres.
/// Squared distances are integers, so the result is bit-identical to
/// `resolution * scipy.ndimage.distance_transform_edt` for maps of practical size.
pub fn distance_transform(free: &[bool], width: usize, height: usize, resolution: f64) -> Vec<f64> {
    assert_eq!(free.len(), width * height);
    let inf = (width * width + height * height + 1) as f64;
    let mut d: Vec<f64> = free.iter().map(|&f| if f { inf } else { 0.0 }).collect();

    let n = width.max(height);
    let mut f = vec![0.0; n];
    let mut out = vec![0.0; n];
    let mut v = vec![0usize; n];
    let mut z = vec![0.0; n + 1];

    for c in 0..width {
        for r in 0..height {
            f[r] = d[r * width + c];
        }
        edt_1d(&f[..height], &mut out[..height], &mut v, &mut z);
        for r in 0..height {
            d[r * width + c] = out[r];
        }
    }
    for r in 0..height {
        let row = &mut d[r * width..(r + 1) * width];
        f[..width].copy_from_slice(row);
        edt_1d(&f[..width], &mut out[..width], &mut v, &mut z);
        row.copy_from_slice(&out[..width]);
    }
    for value in &mut d {
        *value = resolution * value.sqrt();
    }
    d
}

fn edt_1d(f: &[f64], out: &mut [f64], v: &mut [usize], z: &mut [f64]) {
    let n = f.len();
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    for q in 1..n {
        let fq = f[q] + (q * q) as f64;
        let mut s;
        loop {
            let p = v[k];
            s = (fq - f[p] - (p * p) as f64) / (2.0 * (q - p) as f64);
            if s > z[k] || k == 0 {
                break;
            }
            k -= 1;
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f64::INFINITY;
    }
    k = 0;
    for q in 0..n {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let dq = q as f64 - v[k] as f64;
        out[q] = dq * dq + f[v[k]];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edt_matches_brute_force() {
        let (w, h) = (23, 17);
        let free: Vec<bool> = (0..w * h)
            .map(|i| (i * 2654435761usize) % 11 != 0)
            .collect();
        let dt = distance_transform(&free, w, h, 0.05);
        for r in 0..h {
            for c in 0..w {
                let mut best = u64::MAX;
                for r2 in 0..h {
                    for c2 in 0..w {
                        if !free[r2 * w + c2] {
                            let dr = r as i64 - r2 as i64;
                            let dc = c as i64 - c2 as i64;
                            best = best.min((dr * dr + dc * dc) as u64);
                        }
                    }
                }
                assert_eq!(dt[r * w + c], 0.05 * (best as f64).sqrt());
            }
        }
    }

    #[test]
    fn all_free_map_is_rejected() {
        let grey = vec![255u8; 16];
        assert!(matches!(
            GridMap::from_grey(&grey, 4, 4, 0.05, 0.0, 0.0, 0.0),
            Err(MapError::NoObstacles)
        ));
    }
}
