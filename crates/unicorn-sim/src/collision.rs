//! GJK vehicle-vehicle collision test (`f110_gym/envs/collision_models.py`).

type V2 = [f64; 2];

#[inline]
fn dot(a: V2, b: V2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

#[inline]
fn sub(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}

#[inline]
fn triple(a: V2, b: V2, c: V2) -> V2 {
    let ac = dot(a, c);
    let bc = dot(b, c);
    [b[0] * ac - a[0] * bc, b[1] * ac - a[1] * bc]
}

fn furthest(v: &[V2; 4], d: V2) -> usize {
    let mut best = 0;
    let mut best_val = f64::NEG_INFINITY;
    for (i, p) in v.iter().enumerate() {
        let val = dot(*p, d);
        if val > best_val {
            best_val = val;
            best = i;
        }
    }
    best
}

fn support(a: &[V2; 4], b: &[V2; 4], d: V2) -> V2 {
    sub(a[furthest(a, d)], b[furthest(b, [-d[0], -d[1]])])
}

fn average(v: &[V2; 4]) -> V2 {
    let sum = v
        .iter()
        .fold([0.0, 0.0], |acc, p| [acc[0] + p[0], acc[1] + p[1]]);
    [sum[0] / 4.0, sum[1] / 4.0]
}

/// `true` if the two convex quadrilaterals overlap.
pub fn collide(v1: &[V2; 4], v2: &[V2; 4]) -> bool {
    let mut simplex = [[0.0; 2]; 3];
    let mut d = sub(average(v1), average(v2));
    if d == [0.0, 0.0] {
        d[0] = 1.0;
    }
    let mut a = support(v1, v2, d);
    simplex[0] = a;
    if dot(d, a) <= 0.0 {
        return false;
    }
    d = [-a[0], -a[1]];
    let mut index = 0;
    for _ in 0..1000 {
        a = support(v1, v2, d);
        index += 1;
        simplex[index] = a;
        if dot(d, a) <= 0.0 {
            return false;
        }
        let ao = [-a[0], -a[1]];
        if index < 2 {
            let ab = sub(simplex[0], a);
            d = triple(ab, ao, ab);
            if d[0].hypot(d[1]) < 1e-10 {
                d = [ab[1], -ab[0]];
            }
            continue;
        }
        let ab = sub(simplex[1], a);
        let ac = sub(simplex[0], a);
        let acperp = triple(ab, ac, ac);
        if dot(acperp, ao) >= 0.0 {
            d = acperp;
        } else {
            let abperp = triple(ac, ab, ab);
            if dot(abperp, ao) < 0.0 {
                return true;
            }
            simplex[0] = simplex[1];
            d = abperp;
        }
        simplex[1] = simplex[2];
        index -= 1;
    }
    false
}

/// Corners `[rear-left, rear-right, front-right, front-left]` of a car at `pose`.
pub fn vertices(pose: [f64; 3], length: f64, width: f64) -> [V2; 4] {
    let (s, c) = pose[2].sin_cos();
    let corner = |lx: f64, ly: f64| [c * lx - s * ly + pose[0], s * lx + c * ly + pose[1]];
    let (hl, hw) = (length / 2.0, width / 2.0);
    [
        corner(-hl, hw),
        corner(-hl, -hw),
        corner(hl, -hw),
        corner(hl, hw),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: f64 = 0.58;
    const W: f64 = 0.2032;

    #[test]
    fn overlapping_cars_collide() {
        let a = vertices([0.0, 0.0, 0.0], L, W);
        let b = vertices([0.3, 0.05, 0.4], L, W);
        assert!(collide(&a, &b));
    }

    #[test]
    fn separated_cars_do_not_collide() {
        let a = vertices([0.0, 0.0, 0.0], L, W);
        let b = vertices([2.0, 0.0, 0.0], L, W);
        assert!(!collide(&a, &b));
    }

    #[test]
    fn identical_pose_collides() {
        let a = vertices([1.0, 2.0, 0.7], L, W);
        assert!(collide(&a, &a));
    }
}
