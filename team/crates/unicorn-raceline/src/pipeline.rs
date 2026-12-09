//! The speed-profile step on a map folder (speed_profile.py main), used by the speed_profile and make_raceline bins.

use crate::{csvio, settings::Settings, speed, sync};
use std::path::{Path, PathBuf};

/// Profile <map>/raceline/raceline_gb.csv into raceline.csv (or `--out <dir>`), with the settings described in the
/// speed_profile bin; prints a summary.
pub fn run(map_dir: &Path, args: &[String]) -> Result<(), String> {
    let d = map_dir.join("raceline");
    let mut st = Settings::defaults();
    if !args.iter().any(|x| x == "--defaults") {
        st.load_yaml(&d.join("speed_profile.yaml"));
    }
    st.apply_args(args)?;
    let out_dir = args.iter().position(|x| x == "--out").and_then(|i| args.get(i + 1)).map(PathBuf::from);
    let (f, gb) = (d.join("raceline.csv"), d.join("raceline_gb.csv"));
    if !gb.exists() {
        std::fs::copy(&f, &gb).map_err(|e| format!("{}: {e}", gb.display()))?;
    }
    let mut rows = csvio::read(&gb)?;
    let n = rows.len();
    let ds: Vec<f64> = (0..n).map(|i| (rows[(i + 1) % n].x - rows[i].x).hypot(rows[(i + 1) % n].y - rows[i].y).max(1e-3)).collect();
    let g = |k: &str| st.get(k);
    let margin: Vec<f64> = rows.iter().map(|r| r.d_left.min(r.d_right) + g("wall_inflation") - g("half_width")).collect();
    let mut narrow: Vec<bool> = rows.iter().map(|r| g("narrow_width") > 0.0 && r.d_left + r.d_right < g("narrow_width")).collect();
    if narrow.iter().any(|&b| b) && g("narrow_pad") > 0.0 {
        let total = rows[n - 1].s + ds[n - 1];
        let idx: Vec<usize> = (0..n).filter(|&i| narrow[i]).collect();
        narrow = (0..n)
            .map(|i| idx.iter().map(|&j| { let dd = (rows[i].s - rows[j].s).abs(); dd.min(total - dd) }).fold(f64::INFINITY, f64::min) <= g("narrow_pad"))
            .collect();
    }
    let kappa: Vec<f64> = rows.iter().map(|r| r.kappa).collect();
    let vs = (g("steer_margin") > 0.0).then(|| {
        speed::steer_cap(&kappa, g("wheelbase"), g("understeer_d"), g("a_max"), g("c_right"), g("steer_left"), g("steer_right"), g("steer_margin"))
    });
    if let Some(v) = vs.as_ref() {
        let z = v.iter().filter(|&&x| x == 0.0).count();
        if z > 0 {
            println!("  WARNING: {z} points need more than {:.2} x the steering limit even standing still (raceline too tight): held at v_min", g("steer_margin"));
        }
    }
    let (v, ax, _cap, why) = speed::profile(&speed::ProfileIn {
        kappa: &kappa,
        ds: &ds,
        margin: &margin,
        a_y: g("a_y"),
        a_acc: g("a_acc"),
        a_dec: g("a_dec"),
        v_max: g("v_max"),
        err_per_mps: g("err_per_mps"),
        v_proven: g("v_proven"),
        v_min: 0.5,
        width_cap: g("width_cap") != 0.0,
        narrow: Some(&narrow),
        v_narrow: g("v_narrow"),
        tight_kappa: g("tight_kappa"),
        v_tight: g("v_tight"),
        v_steer: vs.as_deref(),
    });
    let t_lap = speed::lap_time(&ds, &v);
    let v_gb: Vec<f64> = rows.iter().map(|r| r.vx).collect();
    for (i, r) in rows.iter_mut().enumerate() {
        r.vx = v[i];
        r.ax = ax[i];
    }
    let dd = out_dir.clone().unwrap_or_else(|| d.clone());
    std::fs::create_dir_all(&dd).map_err(|e| e.to_string())?;
    let fout = dd.join("raceline.csv");
    csvio::write(&fout, &rows).map_err(|e| e.to_string())?;
    st.write_yaml(&dd.join("speed_profile.yaml"), t_lap).map_err(|e| e.to_string())?;
    let src_gw = d.join("global_waypoints.json");
    if src_gw.exists() {
        let gw = if out_dir.is_some() {
            let g2 = dd.join("global_waypoints.json");
            std::fs::copy(&src_gw, &g2).map_err(|e| e.to_string())?;
            g2
        } else {
            src_gw
        };
        let (np, dv) = sync::sync(&dd, Some(&gw))?;
        println!("{}: iqp <- raceline.csv, {np} points{}", gw.display(), dv.map_or(String::new(), |x| format!(", speed changed up to {x:.2} m/s")));
    }
    let mm = |x: &[f64]| (x.iter().copied().fold(f64::INFINITY, f64::min), x.iter().copied().fold(f64::NEG_INFINITY, f64::max));
    let ((v0, v1), (g0, g1)) = (mm(&v), mm(&v_gb));
    println!("{}: v {v0:.2}..{v1:.2} m/s, est lap {t_lap:.2} s (optimizer profile: {g0:.2}..{g1:.2})", fout.display());
    if narrow.iter().any(|&b| b) {
        let mut segs = vec![];
        let mut i = 0;
        while i < n {
            if narrow[i] {
                let j0 = i;
                while i < n && narrow[i] {
                    i += 1;
                }
                segs.push(format!("{:.1}-{:.1}", rows[j0].s, rows[i - 1].s));
            }
            i += 1;
        }
        println!("  narrow sections (s m): {}", segs.join(", "));
    }
    for name in ["width", "narrow", "tight", "steer", "curvature", "v_max"] {
        let c = why.iter().filter(|w| w.name() == name).count();
        println!("  limit {name:9}: {:4.0}% of points", 100.0 * c as f64 / n as f64);
    }
    let lim = g("v_proven") * g("err_per_mps");
    let (imin, mmin) = margin.iter().enumerate().fold((0, f64::INFINITY), |b, (i, &m)| if m < b.1 { (i, m) } else { b });
    println!(
        "  margin < {lim:.2} m (held at v_proven {}): {:.0}% of points, min margin {mmin:.3} m at s {:.1}",
        g("v_proven"),
        100.0 * margin.iter().filter(|&&m| m < lim).count() as f64 / n as f64,
        rows[imin].s
    );
    Ok(())
}
