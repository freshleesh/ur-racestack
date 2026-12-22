//! How far the 2D lidar actually sees in a bag: per-scan farthest return, and the intensity of the returns per
//! 1 m range bin (does the intensity fall to the detection floor before range_max?).
//!
//!     scanrange <bag> [--topic /scan] [--front 30] [--secs 180]

use std::path::PathBuf;
use unicorn_vehid::bag::{for_each, Cdr};

fn f32s(c: &mut Cdr) -> Option<Vec<f32>> {
    let n = c.u32()? as usize;
    (0..n).map(|_| Some(f32::from_le_bytes(c.take(4)?.try_into().ok()?))).collect()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let Some(bag) = a.first().map(PathBuf::from) else {
        eprintln!("usage: scanrange <bag> [--topic /scan]");
        std::process::exit(2);
    };
    let topic = a.iter().position(|x| x == "--topic").and_then(|i| a.get(i + 1)).cloned().unwrap_or("/scan".into());
    let num = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
    // --front 30: only beams within +-30 deg of the sensor's forward axis; --secs 180: only the first 180 s
    let front = num("--front").map(|d| d as f32);
    let secs = num("--secs");
    let mut t_first: Option<f64> = None;
    const NB: usize = 26;
    let mut bins: Vec<Vec<f32>> = vec![vec![]; NB];
    let mut counts = vec![0usize; NB];
    // returns per 15 deg sector (angle in the sensor frame) and their max range
    let mut sect: std::collections::BTreeMap<i32, (usize, usize, f32)> = Default::default();
    let mut beams_per_scan = 0usize;
    let mut far: Vec<f32> = vec![];
    let (mut n_scans, mut range_max, mut beams, mut inf) = (0usize, 0f32, 0usize, 0usize);
    let mut top: Vec<(f32, f32, f64)> = vec![];
    let r = for_each(&bag, &[topic.as_str()], |_, t, b| {
        let t1 = *t_first.get_or_insert(t);
        if secs.is_some_and(|s| t - t1 > s) {
            return;
        }
        let Some(mut c) = Cdr::new(b) else { return };
        let Some(_) = c.header() else { return };
        let mut h = [0f32; 7];
        for v in h.iter_mut() {
            match c.take(4).and_then(|x| x.try_into().ok()) {
                Some(x) => *v = f32::from_le_bytes(x),
                None => return,
            }
        }
        range_max = h[6];
        let (Some(rg), Some(it)) = (f32s(&mut c), f32s(&mut c)) else { return };
        beams_per_scan = rg.len();
        n_scans += 1;
        let mut mx = 0f32;
        for (i, &r) in rg.iter().enumerate() {
            let a = (h[0] + h[2] * i as f32).to_degrees();
            if front.is_some_and(|f| a.abs() > f) {
                continue;
            }
            beams += 1;
            let e = sect.entry((a / 15.0).floor() as i32).or_insert((0, 0, 0.0));
            e.0 += 1;
            // no return: inf / nan / 0 / at or beyond range_max (Hokuyo reports 65.533 m for "no echo")
            if !r.is_finite() || r <= h[5] || r >= h[6] {
                inf += 1;
                continue;
            }
            e.1 += 1;
            e.2 = e.2.max(r);
            mx = mx.max(r);
            let k = (r as usize).min(NB - 1);
            counts[k] += 1;
            if bins[k].len() < 200_000 {
                bins[k].push(it.get(i).copied().unwrap_or(f32::NAN));
            }
            if r > 6.0 {
                top.push((r, it.get(i).copied().unwrap_or(f32::NAN), t));
            }
        }
        far.push(mx);
        let _ = beams_per_scan;
    });
    if let Err(e) = r {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
    if n_scans == 0 {
        eprintln!("no {topic} messages");
        std::process::exit(1);
    }
    far.sort_by(f32::total_cmp);
    let q = |p: f64| far[((far.len() - 1) as f64 * p) as usize];
    println!("{n_scans} scans, range_max {range_max} m, {:.1} % of beams no return", 100.0 * inf as f64 / beams as f64);
    println!("farthest return per scan: median {:.2}  p90 {:.2}  p99 {:.2}  max {:.2} m", q(0.5), q(0.9), q(0.99), q(1.0));
    println!("{beams_per_scan} beams per scan, angle_min..max from the scan header");
    println!(" range bin   returns/scan   intensity p5 / median / p95");
    for (k, v) in bins.iter_mut().enumerate() {
        if v.is_empty() {
            continue;
        }
        v.sort_by(f32::total_cmp);
        let p = |x: f64| v[((v.len() - 1) as f64 * x) as usize];
        println!(" {k:2}-{:2} m   {:9.1}   {:6.1} / {:6.1} / {:6.1}", k + 1, counts[k] as f64 / n_scans as f64, p(0.05), p(0.5), p(0.95));
    }
    println!(" sector deg   beams/scan   returning %   max m");
    for (k, (n, ok, mx)) in &sect {
        println!(" {:4}..{:4}   {:8.1}   {:9.1}   {:6.2}", k * 15, k * 15 + 15, *n as f64 / n_scans as f64, 100.0 * *ok as f64 / (*n).max(1) as f64, mx);
    }
    top.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (r, i, t) in top.iter().take(5) {
        println!("far: {r:.2} m intensity {i:.0} at t {t:.2}");
    }
}
