//! The OpenCV image operations the planner uses, on 8-bit single-channel images.

use std::path::Path;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Gray {
    pub h: usize,
    pub w: usize,
    /// Row-major.
    pub data: Vec<u8>,
}

impl Gray {
    pub fn zeros(h: usize, w: usize) -> Self {
        Self {
            h,
            w,
            data: vec![0; h * w],
        }
    }

    /// `cv2.flip(cv2.imread(path, 0), 0)`.
    ///
    /// Greyscale PNGs decode to the same bytes. Colour images use OpenCV's BGR2GRAY integer formula; that
    /// branch was not compared against cv2 because both maps here are 8-bit greyscale.
    pub fn read_flipped(path: &Path) -> Result<Self, image::ImageError> {
        let img = image::open(path)?;
        let (w, h, data) = match img {
            image::DynamicImage::ImageLuma8(g) => {
                let (w, h) = g.dimensions();
                (w as usize, h as usize, g.into_raw())
            }
            other => {
                let rgb = other.into_rgb8();
                let (w, h) = rgb.dimensions();
                let data = rgb
                    .pixels()
                    .map(|p| {
                        let [r, g, b] = p.0;
                        ((u32::from(b) * 1868 + u32::from(g) * 9617 + u32::from(r) * 4899 + 8192)
                            >> 14) as u8
                    })
                    .collect();
                (w as usize, h as usize, data)
            }
        };
        let mut out = Self { h, w, data };
        out.flip_vertical();
        Ok(out)
    }

    pub fn flip_vertical(&mut self) {
        let (h, w) = (self.h, self.w);
        for r in 0..h / 2 {
            let (top, bottom) = self.data.split_at_mut((h - 1 - r) * w);
            top[r * w..(r + 1) * w].swap_with_slice(&mut bottom[..w]);
        }
    }

    pub fn get(&self, r: usize, c: usize) -> u8 {
        self.data[r * self.w + c]
    }
}

/// One-dimensional min (`is_min`) or max filter of width `2 * half + 1`. The window is clipped at the
/// ends, which is what OpenCV's default morphology border value amounts to.
fn sliding(src: &[u8], half: usize, is_min: bool, out: &mut [u8], deque: &mut Vec<usize>) {
    let n = src.len();
    deque.clear();
    let mut head = 0;
    for i in 0..n + half {
        if i < n {
            let v = src[i];
            while deque.len() > head {
                let back = src[deque[deque.len() - 1]];
                if (is_min && back >= v) || (!is_min && back <= v) {
                    deque.pop();
                } else {
                    break;
                }
            }
            deque.push(i);
        }
        if i >= half {
            let centre = i - half;
            while deque[head] + half < centre {
                head += 1;
            }
            out[centre] = src[deque[head]];
        }
    }
}

fn morph(img: &Gray, half: usize, is_min: bool) -> Gray {
    let (h, w) = (img.h, img.w);
    let mut tmp = img.data.clone();
    let mut deque = Vec::with_capacity(2 * half + 2);
    for r in 0..h {
        let row = &img.data[r * w..(r + 1) * w];
        sliding(row, half, is_min, &mut tmp[r * w..(r + 1) * w], &mut deque);
    }
    let mut out = tmp.clone();
    let mut col = vec![0u8; h];
    let mut res = vec![0u8; h];
    for c in 0..w {
        for r in 0..h {
            col[r] = tmp[r * w + c];
        }
        sliding(&col, half, is_min, &mut res, &mut deque);
        for r in 0..h {
            out[r * w + c] = res[r];
        }
    }
    Gray { h, w, data: out }
}

/// `cv2.morphologyEx(img, cv2.MORPH_OPEN, np.ones((k, k)), iterations=1)` for odd `k`.
pub fn morph_open(img: &Gray, k: usize) -> Gray {
    let half = k / 2;
    morph(&morph(img, half, true), half, false)
}

/// `cv2.distanceTransform(img, cv2.DIST_L2, 5)`.
///
/// The cv2 here runs a HAL path that adds the chamfer weights 1, 1.4 and 2.1969 in single precision, not
/// the fixed-point loop in OpenCV's `distransform.cpp`: at 40 diagonal steps it returns 56.00002, where the
/// fixed-point code gives 55.999756. This reproduces the installed build, checked exactly against it. A build
/// without that HAL would differ by about 3e-4 cells at that distance.
pub fn distance_transform_l2_5(img: &Gray) -> Vec<f32> {
    const HV: f32 = 1.0;
    const DIAG: f32 = 1.4;
    const LONG: f32 = 2.1969;
    const BORDER: usize = 2;
    let (h, w) = (img.h, img.w);
    let step = w + 2 * BORDER;
    let mut t = vec![f32::INFINITY; step * (h + 2 * BORDER)];
    let idx = |r: usize, c: usize| r * step + c;
    for i in 0..h {
        let s = &img.data[i * w..(i + 1) * w];
        for (j, &v) in s.iter().enumerate() {
            let (r, c) = (i + BORDER, j + BORDER);
            if v == 0 {
                t[idx(r, c)] = 0.0;
            } else {
                let mut t0 = t[idx(r - 2, c - 1)] + LONG;
                for cand in [
                    t[idx(r - 2, c + 1)] + LONG,
                    t[idx(r - 1, c - 2)] + LONG,
                    t[idx(r - 1, c - 1)] + DIAG,
                    t[idx(r - 1, c)] + HV,
                    t[idx(r - 1, c + 1)] + DIAG,
                    t[idx(r - 1, c + 2)] + LONG,
                    t[idx(r, c - 1)] + HV,
                ] {
                    if t0 > cand {
                        t0 = cand;
                    }
                }
                t[idx(r, c)] = t0;
            }
        }
    }
    let mut out = vec![0f32; h * w];
    for i in (0..h).rev() {
        for j in (0..w).rev() {
            let (r, c) = (i + BORDER, j + BORDER);
            let mut t0 = t[idx(r, c)];
            for cand in [
                t[idx(r + 2, c + 1)] + LONG,
                t[idx(r + 2, c - 1)] + LONG,
                t[idx(r + 1, c + 2)] + LONG,
                t[idx(r + 1, c + 1)] + DIAG,
                t[idx(r + 1, c)] + HV,
                t[idx(r + 1, c - 1)] + DIAG,
                t[idx(r + 1, c - 2)] + LONG,
                t[idx(r, c + 1)] + HV,
            ] {
                if t0 > cand {
                    t0 = cand;
                }
            }
            t[idx(r, c)] = t0;
            // With no zero pixel at all, cv2 returns FLT_MAX everywhere.
            out[i * w + j] = if t0.is_infinite() { f32::MAX } else { t0 };
        }
    }
    out
}

/// The result of the planner's marker-based watershed.
///
/// The original draws the centerline with `cv2.drawContours(thickness=2)`, labels it with
/// `cv2.connectedComponents` and runs `skimage.segmentation.watershed(-dist, markers, mask=bw)`. A closed
/// polyline is one connected component, so there is a single label, and a single-label watershed fills
/// exactly the mask pixels 4-connected to the markers; the priorities only change the order. So this is a
/// flood fill. The markers are the polyline with a 3x3 brush, a superset of the 2 px line. The two could
/// differ only if a separate mask component touched the brush edge and not the 2 px line.
pub fn track_mask_from_centerline(bw: &Gray, centerline_cells: &[[f64; 2]]) -> Gray {
    let (h, w) = (bw.h, bw.w);
    let mut mask = Gray::zeros(h, w);
    let mut stack = Vec::new();
    let mut seed = |x: i64, y: i64, mask: &mut Gray| {
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (px, py) = (x + dx, y + dy);
                if px < 0 || py < 0 || px >= w as i64 || py >= h as i64 {
                    continue;
                }
                let k = py as usize * w + px as usize;
                if bw.data[k] != 0 && mask.data[k] == 0 {
                    mask.data[k] = 255;
                    stack.push(k);
                }
            }
        }
    };
    let n = centerline_cells.len();
    for i in 0..n {
        // `centerline.astype(int)` truncates toward zero.
        let a = centerline_cells[i];
        let b = centerline_cells[(i + 1) % n];
        let (mut x0, mut y0) = (a[0] as i64, a[1] as i64);
        let (x1, y1) = (b[0] as i64, b[1] as i64);
        let (dx, dy) = ((x1 - x0).abs(), -(y1 - y0).abs());
        let (sx, sy) = (if x0 < x1 { 1 } else { -1 }, if y0 < y1 { 1 } else { -1 });
        let mut err = dx + dy;
        loop {
            seed(x0, y0, &mut mask);
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }
    while let Some(k) = stack.pop() {
        let (r, c) = (k / w, k % w);
        let mut visit = |k2: usize| {
            if bw.data[k2] != 0 && mask.data[k2] == 0 {
                mask.data[k2] = 255;
                stack.push(k2);
            }
        };
        if r > 0 {
            visit(k - w);
        }
        if r + 1 < h {
            visit(k + w);
        }
        if c > 0 {
            visit(k - 1);
        }
        if c + 1 < w {
            visit(k + 1);
        }
    }
    mask
}
