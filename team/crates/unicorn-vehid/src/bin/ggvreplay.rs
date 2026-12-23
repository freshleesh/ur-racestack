//! The online grip envelope (unicorn_ggv) run through a bag's /ff/debug, and the speed profile it gives on the
//! raceline next to the raceline's own.
//!
//!     ggvreplay <bag> <raceline.csv> [--acc 3.0] [--brk 6.0] [--init 4.0] [--lag 0.12]
use std::path::PathBuf;
use unicorn_ggv::{speed_profile, Envelope, Params};
use unicorn_vehid::bag::{for_each, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (Some(bag), Some(rl)) = (a.first().map(PathBuf::from), a.get(1)) else {
        eprintln!("usage: ggvreplay <bag> <raceline.csv> [--acc 3] [--brk 6] [--init 4]");
        std::process::exit(2);
    };
    let num = |k: &str, d: f64| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse().ok()).unwrap_or(d);
    let (acc, brk) = (num("--acc", 3.0), num("--brk", 6.0));
    let mut env = Envelope::new(Params { init: num("--init", 4.0), rise: num("--rise", 0.1), e_ok: num("--e-ok", f64::INFINITY), e_bad: num("--e-bad", f64::INFINITY), ..Default::default() });
    let mut rows: Vec<(f64, [f64; 11])> = vec![];
    for_each(&bag, &["/ff/debug"], |_, t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        if c.layout().is_none() {
            return;
        }
        let Some(n) = c.u32() else { return };
        let Some(d) = c.f64s(n as usize) else { return };
        if d.len() >= 11 {
            let mut r = [0.0; 11];
            r.copy_from_slice(&d[..11]);
            rows.push((t, r));
        }
    })
    .unwrap();
    // e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate, on raceline
    let (mut over_before, mut asked_n) = (0usize, 0usize);
    let lag = num("--lag", 0.12);
    let mut hist: std::collections::VecDeque<(f64, f64)> = Default::default();
    let mut t_print = rows.first().map_or(0.0, |r| r.0);
    let t0 = t_print;
    for w in rows.windows(2) {
        let (t, r) = w[1];
        let dt = (t - w[0].0).clamp(0.0, 0.1);
        let (v, yaw) = (r[8], r[9]);
        // asked = v^2 * kappa_ff of `lag` ago
        hist.push_back((t, r[2]));
        while hist.len() > 1 && hist[1].0 <= t - lag {
            hist.pop_front();
        }
        let asked = v * v * hist[0].1;
        if v > 1.0 && asked.abs() > 1.5 {
            asked_n += 1;
            if asked.abs() > env.limit(v, asked.signum()) {
                over_before += 1;
            }
        }
        env.update_e(v, v * yaw, asked, r[0], dt);
        if t - t_print >= 10.0 {
            t_print = t;
            let row: Vec<String> = [2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0].iter().map(|&v| format!("{:.2}/{:.2}", env.limit(v, 1.0), env.limit(v, -1.0))).collect();
            println!("t {:5.1} s  limit L/R at 2.0..5.0 m/s: {}", t - t0, row.join(" "));
        }
    }
    println!("samples asking > 1.5 m/s^2: {asked_n}; asking above the limit learned so far: {:.0} %  (ok {}, understeer {})", 100.0 * over_before as f64 / asked_n.max(1) as f64, env.n_ok, env.n_us);
    // raceline
    let txt = std::fs::read_to_string(rl).unwrap();
    let mut lines = txt.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').map(str::trim).collect();
    let col = |n: &str| head.iter().position(|h| *h == n).unwrap();
    let (is, ik, iv) = (col("s_m"), col("kappa_radpm"), col("vx_mps"));
    let rows: Vec<Vec<f64>> = lines.filter_map(|l| l.split(',').map(|v| v.trim().parse().ok()).collect()).collect();
    let s: Vec<f64> = rows.iter().map(|r| r[is]).collect();
    let k: Vec<f64> = rows.iter().map(|r| r[ik]).collect();
    let v_old: Vec<f64> = rows.iter().map(|r| r[iv]).collect();
    let ds = s[1] - s[0];
    let vmax = v_old.iter().copied().fold(0.0, f64::max);
    let v_new = speed_profile(&k, ds, &env, acc, brk, vmax);
    let lap = |v: &[f64]| v.iter().map(|x| ds / x.max(0.3)).sum::<f64>();
    println!("raceline {:.1} m: lap time from the profile  current {:.2} s  ->  learned envelope {:.2} s (acc {acc}, brake {brk})", s[s.len() - 1] + ds, lap(&v_old), lap(&v_new));
    println!("   s m   kappa   v now   v new   a_y now  a_y new");
    for i in (0..s.len()).step_by((1.0 / ds) as usize) {
        println!(" {:5.1}  {:+.2}   {:5.2}   {:5.2}    {:4.2}     {:4.2}", s[i], k[i], v_old[i], v_new[i], v_old[i] * v_old[i] * k[i].abs(), v_new[i] * v_new[i] * k[i].abs());
    }
}
