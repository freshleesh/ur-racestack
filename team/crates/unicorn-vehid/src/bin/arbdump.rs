//! Debug: /vesc/arbiter/state values over a bag (mode, servo, rc_steer, rc_thr; x1000), every 0.5 s, plus mode counts.
use std::path::Path;
use unicorn_vehid::bag::{self, Cdr};
fn main() {
    let b = std::env::args().nth(1).unwrap();
    let mut rows: Vec<(f64, Vec<i16>)> = vec![];
    bag::for_each(Path::new(&b), &["/vesc/arbiter/state"], |_, t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        c.layout();
        let n = c.u32().unwrap_or(0) as usize;
        let v: Vec<i16> = (0..n).filter_map(|_| c.i16()).collect();
        rows.push((t, v));
    })
    .unwrap();
    let mut modes = std::collections::BTreeMap::new();
    for r in &rows {
        *modes.entry(r.1.first().copied().unwrap_or(-1)).or_insert(0) += 1;
    }
    println!("{} msgs, modes {modes:?}", rows.len());
    let t0 = rows.first().map_or(0.0, |r| r.0);
    let mut last = -1.0;
    for r in &rows {
        if r.0 - last >= 2.0 {
            println!("{:7.2} {:?}", r.0 - t0, r.1);
            last = r.0;
        }
    }
}
