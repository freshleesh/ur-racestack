//! Times the ray marching kernels on a fixed query set from a `pf_rays` fixture.
//! `ray_bench <rays.bin> [repeats]`; compare with `baseline/bench_range_libc.py` on the same file.

use std::path::PathBuf;
use std::time::Instant;
use unicorn_pf::raycaster::{load_map_yaml, RaycastEngine};
use unicorn_pf::{AngleTable, Exec};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let b = std::fs::read(&args[1]).unwrap();
    let repeats: usize = args.get(2).map_or(20, |v| v.parse().unwrap());
    let u = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as usize;
    let (n, m, k) = (u(0), u(4), u(8));
    let f = |off: usize, count: usize| -> Vec<f32> {
        b[off..off + 4 * count]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| f32::from_le_bytes(*c))
            .collect()
    };
    let mut off = 12 + 4 * (n * 3 + n);
    let aq: Vec<[f32; 3]> = f(off, m * 3).as_chunks::<3>().0.to_vec();
    off += 4 * m * 3;
    let ang = f(off, k);
    let stack = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack");
    let map = load_map_yaml(stack.join("stack_master/maps/f/f.yaml")).unwrap();
    let engine = RaycastEngine::new(&map, 10.0).unwrap();
    let rm = engine.ray_marching();
    let table = AngleTable::new(&ang);
    let mut out = vec![0.0; m * k];
    let mut best = [f64::MAX; 2];
    for _ in 0..repeats {
        let t0 = Instant::now();
        rm.calc_range_repeat_angles(&aq, &ang, &mut out, &Exec::Serial);
        best[0] = best[0].min(t0.elapsed().as_secs_f64());
        let t0 = Instant::now();
        rm.calc_range_repeat_angles_table(&aq, &table, &mut out, &Exec::Serial);
        best[1] = best[1].min(t0.elapsed().as_secs_f64());
    }
    let rays = (m * k) as f64;
    println!(
        "rays {} exact {:.2} ns/ray, table {:.2} ns/ray (best of {repeats})",
        m * k,
        best[0] / rays * 1e9,
        best[1] / rays * 1e9
    );
}
