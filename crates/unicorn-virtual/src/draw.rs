//! The two OpenCV drawing calls of `GymBridge._render_obstacles_on_map`, on a grey image with its
//! origin at the top left: `cv2.rectangle(..., thickness=-1)` and `cv2.fillPoly(LINE_8)`.

const XY_SHIFT: i32 = 16;
const XY_ONE: i64 = 1 << XY_SHIFT;

/// Grey image, row-major with row 0 at the top.
#[derive(Debug, Clone, PartialEq)]
pub struct GreyImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl GreyImage {
    #[inline]
    fn set(&mut self, x: i64, y: i64, v: u8) {
        if x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height {
            let i = y as usize * self.width + x as usize;
            self.data[i] = v;
        }
    }

    /// Filled axis-aligned rectangle, both corners inclusive, clipped to the image.
    pub fn fill_rect(&mut self, x1: i64, y1: i64, x2: i64, y2: i64, v: u8) {
        let (xa, xb) = (x1.min(x2), x1.max(x2));
        let (ya, yb) = (y1.min(y2), y1.max(y2));
        for y in ya.max(0)..=yb.min(self.height as i64 - 1) {
            for x in xa.max(0)..=xb.min(self.width as i64 - 1) {
                self.data[y as usize * self.width + x as usize] = v;
            }
        }
    }

    /// `cv::Line` with 8-connectivity (`LineIterator(..., leftToRight = true)`). Points outside the
    /// image are skipped; OpenCV clips the segment first, which can shift the rasterization of a
    /// segment that leaves the image.
    fn line(&mut self, a: (i64, i64), b: (i64, i64), v: u8) {
        let (mut p, mut dx, mut dy) = (a, b.0 - a.0, b.1 - a.1);
        if dx < 0 {
            dx = -dx;
            dy = -dy;
            p = b;
        }
        let mut delta_y = 1i64;
        if dy < 0 {
            dy = -dy;
            delta_y = -1;
        }
        let vert = dy > dx;
        let (major, minor) = if vert { (dy, dx) } else { (dx, dy) };
        let (step_major, step_minor) = if vert { (delta_y, 1) } else { (1, delta_y) };
        let mut err = major - (minor + minor);
        let plus = major + major;
        let minus = -(minor + minor);
        for _ in 0..=major {
            self.set(p.0, p.1, v);
            let neg = err < 0;
            err += minus + if neg { plus } else { 0 };
            if vert {
                p.1 += step_major;
                if neg {
                    p.0 += step_minor;
                }
            } else {
                p.0 += step_major;
                if neg {
                    p.1 += step_minor;
                }
            }
        }
    }

    /// `cv2.fillPoly(img, [points], v)`: outline with [`Self::line`], then the even-odd scanline
    /// fill of `FillEdgeCollection` in 16.16 fixed point.
    pub fn fill_poly(&mut self, points: &[(i64, i64)], v: u8) {
        struct Edge {
            y0: i64,
            y1: i64,
            x: i64,
            dx: i64,
        }
        let n = points.len();
        if n == 0 {
            return;
        }
        let mut edges = Vec::with_capacity(n);
        let mut pt0 = points[n - 1];
        for &pt1 in points {
            self.line(pt0, pt1, v);
            if pt0.1 != pt1.1 {
                let (x0f, x1f) = (pt0.0 << XY_SHIFT, pt1.0 << XY_SHIFT);
                let dx = (x1f - x0f) / (pt1.1 - pt0.1);
                edges.push(if pt0.1 < pt1.1 {
                    Edge {
                        y0: pt0.1,
                        y1: pt1.1,
                        x: x0f,
                        dx,
                    }
                } else {
                    Edge {
                        y0: pt1.1,
                        y1: pt0.1,
                        x: x1f,
                        dx,
                    }
                });
            }
            pt0 = pt1;
        }
        if edges.len() < 2 {
            return;
        }
        let y_min = edges.iter().map(|e| e.y0).min().unwrap_or(0);
        let y_max = edges
            .iter()
            .map(|e| e.y1)
            .max()
            .unwrap_or(0)
            .min(self.height as i64);
        let delta = XY_ONE - 1;
        let mut xs = Vec::new();
        for y in y_min.max(0)..y_max {
            xs.clear();
            for e in &edges {
                if e.y0 <= y && y < e.y1 {
                    xs.push(e.x + e.dx * (y - e.y0));
                }
            }
            xs.sort_unstable();
            for k in (0..xs.len() & !1).step_by(2) {
                let x1 = (xs[k] + delta) >> XY_SHIFT;
                let x2 = xs[k + 1] >> XY_SHIFT;
                if x1 < self.width as i64 && x2 >= 0 {
                    for x in x1.max(0)..=x2.min(self.width as i64 - 1) {
                        self.data[y as usize * self.width + x as usize] = v;
                    }
                }
            }
        }
    }
}
