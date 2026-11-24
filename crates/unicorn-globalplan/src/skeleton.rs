//! `skimage.morphology.skeletonize(image, method='lee')` for a 2-D image.
//!
//! Port of `_skeletonize_lee_cy.pyx.in` (scikit-image 0.26). A 2-D input is the 3-plane padded volume of
//! the original, so only borders 4, 3, 2, 1 are swept and the planes p-1 and p+1 of every neighbourhood
//! are zero. The tables keep the original's 27-voxel numbering.

use crate::image_ops::Gray;

const fn euler_lut() -> [i32; 256] {
    const ARR: [i32; 128] = [
        1, -1, -1, 1, -3, -1, -1, 1, -1, 1, 1, -1, 3, 1, 1, -1, -3, -1, 3, 1, 1, -1, 3, 1, -1, 1,
        1, -1, 3, 1, 1, -1, -3, 3, -1, 1, 1, 3, -1, 1, -1, 1, 1, -1, 3, 1, 1, -1, 1, 3, 3, 1, 5, 3,
        3, 1, -1, 1, 1, -1, 3, 1, 1, -1, -7, -1, -1, 1, -3, -1, -1, 1, -1, 1, 1, -1, 3, 1, 1, -1,
        -3, -1, 3, 1, 1, -1, 3, 1, -1, 1, 1, -1, 3, 1, 1, -1, -3, 3, -1, 1, 1, 3, -1, 1, -1, 1, 1,
        -1, 3, 1, 1, -1, 1, 3, 3, 1, 5, 3, 3, 1, -1, 1, 1, -1, 3, 1, 1, -1,
    ];
    let mut lut = [0i32; 256];
    let mut i = 0;
    while i < 128 {
        lut[2 * i + 1] = ARR[i];
        i += 1;
    }
    lut
}

const LUT: [i32; 256] = euler_lut();

const NEIGHB_IDX: [[usize; 7]; 8] = [
    [2, 1, 11, 10, 5, 4, 14],
    [0, 9, 3, 12, 1, 10, 4],
    [8, 7, 17, 16, 5, 4, 14],
    [6, 15, 7, 16, 3, 12, 4],
    [20, 23, 19, 22, 11, 14, 10],
    [18, 21, 9, 12, 19, 22, 10],
    [26, 23, 17, 14, 25, 22, 16],
    [24, 25, 15, 16, 21, 22, 12],
];

type Oct = (&'static [usize; 7], &'static [&'static [usize]; 7]);

const OCTREE: [Oct; 8] = [
    (
        &[0, 1, 3, 4, 9, 10, 12],
        &[&[], &[2], &[3], &[2, 3, 4], &[5], &[2, 5, 6], &[3, 5, 7]],
    ),
    (
        &[1, 4, 10, 2, 5, 11, 13],
        &[&[1], &[1, 3, 4], &[1, 5, 6], &[], &[4], &[6], &[4, 6, 8]],
    ),
    (
        &[3, 4, 12, 6, 7, 14, 15],
        &[&[1], &[1, 2, 4], &[1, 5, 7], &[], &[4], &[7], &[4, 7, 8]],
    ),
    (
        &[4, 5, 13, 7, 15, 8, 16],
        &[&[1, 2, 3], &[2], &[2, 6, 8], &[3], &[3, 7, 8], &[], &[8]],
    ),
    (
        &[9, 10, 12, 17, 18, 20, 21],
        &[&[1], &[1, 2, 6], &[1, 3, 7], &[], &[6], &[7], &[6, 7, 8]],
    ),
    (
        &[10, 11, 13, 18, 21, 19, 22],
        &[&[1, 2, 5], &[2], &[2, 4, 8], &[5], &[5, 7, 8], &[], &[8]],
    ),
    (
        &[12, 14, 15, 20, 21, 23, 24],
        &[&[1, 3, 5], &[3], &[3, 4, 8], &[5], &[5, 6, 8], &[], &[8]],
    ),
    (
        &[13, 15, 16, 21, 22, 24, 25],
        &[&[2, 4, 6], &[3, 4, 7], &[4], &[5, 6, 7], &[6], &[7], &[]],
    ),
];

fn octree_labeling(octant: usize, label: u8, cube: &mut [u8; 26]) {
    let (indices, lists) = OCTREE[octant - 1];
    for (&idx, list) in indices.iter().zip(lists.iter()) {
        if cube[idx] == 1 {
            cube[idx] = label;
            for &o in list.iter() {
                octree_labeling(o, label, cube);
            }
        }
    }
}

fn is_simple_point(n: &[u8; 27]) -> bool {
    let mut cube = [0u8; 26];
    cube[..13].copy_from_slice(&n[..13]);
    cube[13..].copy_from_slice(&n[14..]);
    let mut label = 2u8;
    for i in 0..26 {
        if cube[i] == 1 {
            let octant = match i {
                0 | 1 | 3 | 4 | 9 | 10 | 12 => 1,
                2 | 5 | 11 | 13 => 2,
                6 | 7 | 14 | 15 => 3,
                8 | 16 => 4,
                17 | 18 | 20 | 21 => 5,
                19 | 22 => 6,
                23 | 24 => 7,
                _ => 8,
            };
            octree_labeling(octant, label, &mut cube);
            label += 1;
            if label - 2 >= 2 {
                return false;
            }
        }
    }
    true
}

fn is_euler_invariant(n: &[u8; 27]) -> bool {
    let mut euler = 0;
    for idx in &NEIGHB_IDX {
        let mut v = 1usize;
        for (j, &i) in idx.iter().enumerate() {
            if n[i] == 1 {
                v |= 1 << (7 - j);
            }
        }
        euler += LUT[v];
    }
    euler == 0
}

/// Plane p of the 27-neighbourhood (r in -1..=1, c in -1..=1) as the original numbers it. The other two
/// planes stay zero because the input is 2-D.
#[inline]
fn neighborhood(img: &[u8], step: usize, k: usize) -> [u8; 27] {
    let mut n = [0u8; 27];
    n[9] = img[k - step - 1];
    n[10] = img[k - 1];
    n[11] = img[k + step - 1];
    n[12] = img[k - step];
    n[13] = img[k];
    n[14] = img[k + step];
    n[15] = img[k - step + 1];
    n[16] = img[k + 1];
    n[17] = img[k + step + 1];
    n
}

/// Returns 255 on the skeleton and 0 elsewhere (the uint8 image `extract_centerline` hands to findContours).
pub fn skeletonize_lee(image: &Gray) -> Gray {
    let (h, w) = (image.h, image.w);
    let step = w + 2;
    let mut img = vec![0u8; step * (h + 2)];
    // Foreground pixels in raster order. Sweeping this list instead of the whole image visits the same
    // pixels in the same order, and it shrinks as pixels are removed.
    let mut fg = Vec::new();
    for r in 0..h {
        for c in 0..w {
            if image.data[r * w + c] != 0 {
                let k = (r + 1) * step + c + 1;
                img[k] = 1;
                fg.push(k);
            }
        }
    }
    const BORDERS: [u8; 4] = [4, 3, 2, 1];
    let mut candidates: Vec<usize> = Vec::new();
    let mut unchanged = 0;
    while unchanged < BORDERS.len() {
        unchanged = 0;
        for &border in &BORDERS {
            candidates.clear();
            for &k in &fg {
                let is_border = match border {
                    1 => img[k - 1] == 0,
                    2 => img[k + 1] == 0,
                    3 => img[k + step] == 0,
                    _ => img[k - step] == 0,
                };
                if !is_border {
                    continue;
                }
                let n = neighborhood(&img, step, k);
                let endpoint = n.iter().map(|&v| i32::from(v)).sum::<i32>() == 2;
                if endpoint || !is_euler_invariant(&n) || !is_simple_point(&n) {
                    continue;
                }
                candidates.push(k);
            }
            let mut no_change = true;
            for &k in &candidates {
                let n = neighborhood(&img, step, k);
                if is_simple_point(&n) {
                    img[k] = 0;
                    no_change = false;
                }
            }
            if no_change {
                unchanged += 1;
            } else {
                fg.retain(|&k| img[k] != 0);
            }
        }
    }
    let mut out = Gray::zeros(h, w);
    for &k in &fg {
        let (r, c) = (k / step - 1, k % step - 1);
        out.data[r * w + c] = 255;
    }
    out
}
