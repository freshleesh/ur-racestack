//! What the speed ILC (unicorn_ilc::SpeedIlc) would learn from a bag's /ff/debug, lap by lap, and where.
//!
//!     ilcspeed <bag> <raceline length m> [--laps 8]
//!
//! Prints per lap: share of the lap slowed / sped up and the factor range; at the end, the factor along the line
//! (every 1 m) with the lap's worst understeer ratio and |e| there.
use std::path::PathBuf;
use unicorn_ilc::{SpeedIlc, SpeedParams};
use unicorn_vehid::bag::{for_each, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (Some(bag), Some(len)) = (a.first().map(PathBuf::from), a.get(1).and_then(|v| v.parse::<f64>().ok())) else {
        eprintln!("usage: ilcspeed <bag> <raceline length m>");
        std::process::exit(2);
    };
    let mut ilc = SpeedIlc::new(len, SpeedParams::default());
    let mut rows: Vec<[f64; 11]> = vec![];
    for_each(&bag, &["/ff/debug"], |_, _, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        if c.layout().is_none() {
            return;
        }
        let Some(n) = c.u32() else { return };
        let Some(d) = c.f64s(n as usize) else { return };
        if d.len() >= 11 {
            let mut r = [0.0; 11];
            r.copy_from_slice(&d[..11]);
            rows.push(r);
        }
    })
    .unwrap_or_else(|e| {
        eprintln!("error: {e}");
        std::process::exit(1);
    });
    let mut lap = 0;
    let on = rows.iter().filter(|r| r[10] > 0.5).count();
    let smax = rows.iter().map(|r| r[7]).fold(0.0, f64::max);
    println!("on the raceline in {on} of {} samples; s up to {smax:.1} m", rows.len());
    for r in &rows {
        // e, e_psi, kappa_ff, kappa_cmd, delta, v_cmd, g, s, v, yaw_rate, on raceline
        if r[8] < 0.5 {
            continue;
        }
        // today's bags have no raceline s on a local plan (field 11 since 12-22): samples on the raceline only
        if r[10] < 0.5 {
            continue;
        }
        if let Some(st) = ilc.push(r[7], r[0], r[8], r[9], r[3]) {
            lap += 1;
            println!("lap {lap}: {} slowed {:4.1} %, sped up {:4.1} %, factor {:.3}..{:.3}",
                if st.learned { "learned" } else { "skipped" }, st.down * 100.0, st.up * 100.0, st.f_min, st.f_max);
        }
    }
    println!("{} samples on /ff/debug\nfactor along the line (every 1 m):", rows.len());
    let step = (1.0 / ilc.ds).round() as usize;
    for i in (0..ilc.n()).step_by(step.max(1)) {
        print!("{:5.1}:{:.3} ", i as f64 * ilc.ds, ilc.f[i]);
        if (i / step) % 8 == 7 {
            println!();
        }
    }
    println!();
}
