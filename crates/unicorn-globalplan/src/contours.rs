//! `cv2.findContours(image, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)`.
//!
//! Port of OpenCV's `ContourScanner_` (`modules/imgproc/src/contours_new.cpp`, OpenCV 5), including the
//! tree-to-output ordering of `contourTreeToResults`. Contour start point, direction and order all feed
//! the rest of the pipeline, so they are kept exactly.

use crate::image_ops::Gray;

#[derive(Debug, Clone)]
pub struct Contour {
    /// `[x, y]` pixels in image coordinates.
    pub points: Vec<[i32; 2]>,
    /// `hierarchy[0][i][2]`: first child, -1 if none.
    pub first_child: i32,
    /// `hierarchy[0][i][3]`: parent, -1 if none.
    pub parent: i32,
}

const DELTA: [(i32, i32); 8] = [
    (1, 0),
    (1, -1),
    (0, -1),
    (-1, -1),
    (-1, 0),
    (-1, 1),
    (0, 1),
    (1, 1),
];
const MASK8_RIGHT: i8 = -128;
const MASK8_FLAGS: i32 = -2;
const MASK8_LVAL: i32 = 0x7f;
const MAX_SIZE: i8 = 16;

struct Node {
    is_hole: bool,
    origin: (i32, i32),
    brect: (i32, i32, i32, i32),
    parent: i32,
    first_child: i32,
    next: i32,
    prev: i32,
    ctable_next: i32,
    points: Vec<[i32; 2]>,
}

struct Scanner {
    img: Vec<i8>,
    step: i32,
    h: i32,
    w: i32,
    nodes: Vec<Node>,
    ctable: [i32; 128],
    nbd: i8,
}

impl Scanner {
    #[inline]
    fn delta(&self, s: i8) -> i32 {
        let (dx, dy) = DELTA[(s % 8) as usize];
        dx + dy * self.step
    }

    #[inline]
    fn px(&self, k: i32) -> i8 {
        self.img[k as usize]
    }

    /// `icvFetchContourEx<schar>` with `isDirect`, which stores every step.
    fn fetch(
        &mut self,
        start: (i32, i32),
        nbd: i8,
        is_hole: bool,
        origin: (i32, i32),
    ) -> (Vec<[i32; 2]>, (i32, i32, i32, i32)) {
        let i0 = start.1 * self.step + start.0;
        let mut pt = origin;
        let (mut rx, mut ry, mut rw, mut rh) = (pt.0, pt.1, pt.0, pt.1);
        let mut pts = Vec::new();
        let mut s_end: i8 = if is_hole { 0 } else { 4 };
        let mut s = s_end;
        let mut i1;
        loop {
            s = (s - 1) & 7;
            i1 = i0 + self.delta(s);
            if self.px(i1) != 0 || s == s_end {
                break;
            }
        }
        if s == s_end {
            self.img[i0 as usize] = nbd | MASK8_RIGHT;
            pts.push([pt.0, pt.1]);
        } else {
            let mut i3 = i0;
            let mut prev_s = s ^ 4;
            let mut i4 = i0;
            loop {
                s_end = s;
                s = s.min(15);
                while s < MAX_SIZE - 1 {
                    s += 1;
                    i4 = i3 + self.delta(s);
                    if self.px(i4) != 0 {
                        break;
                    }
                }
                s &= 7;
                if (s as u32).wrapping_sub(1) < s_end as u32 {
                    self.img[i3 as usize] = nbd | MASK8_RIGHT;
                } else if self.px(i3) == 1 {
                    self.img[i3 as usize] = nbd;
                }
                pts.push([pt.0, pt.1]);
                if s != prev_s {
                    if pt.0 < rx {
                        rx = pt.0;
                    } else if pt.0 > rw {
                        rw = pt.0;
                    }
                    if pt.1 < ry {
                        ry = pt.1;
                    } else if pt.1 > rh {
                        rh = pt.1;
                    }
                }
                prev_s = s;
                let (dx, dy) = DELTA[s as usize];
                pt = (pt.0 + dx, pt.1 + dy);
                if i4 == i0 && i3 == i1 {
                    break;
                }
                i3 = i4;
                s = (s + 4) & 7;
            }
        }
        rw -= rx - 1;
        rh -= ry - 1;
        (pts, (rx, ry, rw, rh))
    }

    /// `icvTraceContour<schar>`.
    fn trace(&self, start: (i32, i32), end: (i32, i32), is_hole: bool) -> bool {
        let stop = end.1 * self.step + end.0;
        let i0 = start.1 * self.step + start.0;
        let s_end: i8 = if is_hole { 0 } else { 4 };
        let mut s = s_end;
        let mut i1;
        loop {
            s = (s - 1) & 7;
            i1 = i0 + self.delta(s);
            if self.px(i1) != 0 || s == s_end {
                break;
            }
        }
        let mut i3 = i0;
        if s == s_end {
            return i3 == stop;
        }
        let mut i4 = i0;
        loop {
            s = s.min(15);
            while s < MAX_SIZE - 1 {
                s += 1;
                i4 = i3 + self.delta(s);
                if self.px(i4) != 0 {
                    break;
                }
            }
            if i3 == stop {
                if self.px(i3) & MASK8_RIGHT == 0 {
                    return true;
                }
                let mut t = s;
                loop {
                    t = (t - 1) & 7;
                    let i5 = i3 + self.delta(t);
                    if self.px(i5) != 0 {
                        break;
                    }
                    if t == 0 {
                        return true;
                    }
                }
            }
            if i4 == i0 && i3 == i1 {
                break;
            }
            i3 = i4;
            s = (s + 4) & 7;
        }
        false
    }

    fn find_first_bounding(&self, last_pos: (i32, i32), y: i32, lval: i32, par: i32) -> i32 {
        let end = (last_pos.0, y);
        let mut res = par;
        let mut cur = self.ctable[lval as usize];
        while cur != -1 {
            let e = &self.nodes[cur as usize];
            if last_pos.0 - e.brect.0 < e.brect.2 && last_pos.1 - e.brect.1 < e.brect.3 {
                if res != -1 {
                    let r = &self.nodes[res as usize];
                    if self.trace(r.origin, end, r.is_hole) {
                        break;
                    }
                }
                res = cur;
            }
            cur = e.ctable_next;
        }
        res
    }

    /// `contourScan`. Returns true when a contour was stored.
    fn contour_scan(
        &mut self,
        prev: i32,
        p: i32,
        last_pos: &mut (i32, i32),
        x: i32,
        y: i32,
    ) -> bool {
        let mut is_hole = false;
        if !(prev == 0 && p == 1) {
            if p != 0 || prev < 1 {
                return false;
            }
            if prev & MASK8_FLAGS != 0 {
                last_pos.0 = x - 1;
            }
            is_hole = true;
        }
        let mut main_parent;
        if !is_hole || last_pos.0 <= 0 {
            main_parent = 0;
        } else {
            let lval =
                i32::from(self.img[(last_pos.1 * self.step + last_pos.0) as usize]) & MASK8_LVAL;
            main_parent = self.find_first_bounding(*last_pos, y, lval, -1);
            if main_parent < 0 {
                // OpenCV's tree.elem(-1) asserts here. Attach to the frame instead of aborting.
                main_parent = 0;
            }
            let e = &self.nodes[main_parent as usize];
            if e.is_hole == is_hole {
                main_parent = if e.parent != -1 { e.parent } else { 0 };
            }
        }
        last_pos.0 = x - i32::from(is_hole);

        let start = (x - i32::from(is_hole), y);
        let lval = self.nbd;
        let mut nb = (i32::from(self.nbd) + 1) & MASK8_LVAL;
        if nb == 0 {
            nb = 3;
        }
        self.nbd = nb as i8;
        let origin = (start.0 - 1, start.1 - 1);
        let (points, mut brect) = self.fetch(start, lval, is_hole, origin);
        brect.0 += 1;
        brect.1 += 1;
        let idx = self.nodes.len() as i32;
        let ctable_next = self.ctable[lval as usize];
        self.ctable[lval as usize] = idx;
        self.nodes.push(Node {
            is_hole,
            origin: start,
            brect,
            parent: main_parent,
            first_child: -1,
            next: -1,
            prev: -1,
            ctable_next,
            points,
        });
        // addChild prepends: later contours come first among their siblings.
        let old_first = self.nodes[main_parent as usize].first_child;
        if old_first != -1 {
            self.nodes[old_first as usize].prev = idx;
            self.nodes[idx as usize].next = old_first;
        }
        self.nodes[main_parent as usize].first_child = idx;
        true
    }

    fn run(&mut self) {
        let mut last_pos = (0, 1);
        let width = self.w - 1;
        let height = self.h - 1;
        let mut x = 1;
        let mut y = 1;
        let mut prev = i32::from(self.img[(y * self.step + x - 1) as usize]);
        while y < height {
            let row = (y * self.step) as usize;
            while x < width {
                let mut p = i32::from(self.img[row + x as usize]);
                while x < width && p == prev {
                    x += 1;
                    if x < width {
                        p = i32::from(self.img[row + x as usize]);
                    }
                }
                if x >= width {
                    break;
                }
                if self.contour_scan(prev, p, &mut last_pos, x, y) {
                    // findNext restarts one pixel on and re-reads prev from the updated image.
                    x += 1;
                    prev = i32::from(self.img[row + x as usize - 1]);
                    continue;
                }
                prev = p;
                if prev & MASK8_FLAGS != 0 {
                    last_pos.0 = x;
                }
                x += 1;
            }
            last_pos = (0, y + 1);
            x = 1;
            prev = 0;
            y += 1;
        }
    }
}

/// Contours in the order cv2 returns them, with the two hierarchy fields the planner reads.
pub fn find_contours_ccomp(image: &Gray) -> Vec<Contour> {
    let (h, w) = (image.h as i32 + 2, image.w as i32 + 2);
    let mut img = vec![0i8; (h * w) as usize];
    for r in 0..image.h {
        for c in 0..image.w {
            if image.data[r * image.w + c] != 0 {
                img[(r + 1) * w as usize + c + 1] = 1;
            }
        }
    }
    let root = Node {
        is_hole: true,
        origin: (0, 0),
        brect: (0, 0, w, h),
        parent: -1,
        first_child: -1,
        next: -1,
        prev: -1,
        ctable_next: -1,
        points: Vec::new(),
    };
    let mut sc = Scanner {
        img,
        step: w,
        h,
        w,
        nodes: vec![root],
        ctable: [-1; 128],
        nbd: 2,
    };
    sc.run();

    // TreeIterator: pre-order over the tree, children first-to-last, root skipped.
    let mut order = Vec::with_capacity(sc.nodes.len());
    let mut stack = vec![0i32];
    while let Some(idx) = stack.pop() {
        if idx != 0 {
            order.push(idx);
        }
        let mut children = Vec::new();
        let mut c = sc.nodes[idx as usize].first_child;
        while c != -1 {
            children.push(c);
            c = sc.nodes[c as usize].next;
        }
        for &c in children.iter().rev() {
            stack.push(c);
        }
    }
    let mut mapping = vec![-1i32; sc.nodes.len()];
    for (i, &idx) in order.iter().enumerate() {
        mapping[idx as usize] = i as i32;
    }
    let map = |v: i32| if v < 0 { -1 } else { mapping[v as usize] };
    let mut out = Vec::with_capacity(order.len());
    for &idx in &order {
        let node = &mut sc.nodes[idx as usize];
        let points = std::mem::take(&mut node.points);
        out.push(Contour {
            points,
            first_child: map(node.first_child),
            parent: map(node.parent),
        });
    }
    out
}
