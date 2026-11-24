//! UR Pitwall — Unicorn Racing race-engineering viewer.
//!
//! ```text
//! ur-pitwall --connect <car_ip>[:7400] [--token T] [--record F.urtel] [--follow]
//! ur-pitwall --replay <file>... [--seek S] [--play] [--speed X] [--focus N] [--follow]
//! ur-pitwall <file>...                      (same as --replay)
//! ur-pitwall record --connect <car_ip> --out F.urtel [--token T] [--seconds N]   (headless)
//! ur-pitwall pose --connect <car_ip> --token T --pose X,Y,YAW      (headless initial pose)
//! ur-pitwall info <file>...                 (summary: laps, passes, states, acks)
//! common: --renderer wgpu|glow   --size WxH   --mu μ   --shot <delay_s> <out.ppm> [--exit]
//! ```
//!
//! Rendering: wgpu (Vulkan, high-performance adapter) first, glow (OpenGL) as fallback;
//! the adapter is logged at start and shown in the header. See docs/PITWALL.md.

mod app;
mod cards;
mod map;
mod plots;
mod source;
mod store;
mod theme;

use source::{Live, Source};
use std::time::{Duration, Instant};
use store::Store;

fn usage() -> ! {
    eprintln!(
        "usage: ur-pitwall --connect HOST[:PORT] [--token T] [--record F.urtel] [--follow]\n\
         \x20      ur-pitwall [--replay] FILE... [--seek S] [--play] [--speed X] [--focus N] [--follow]\n\
         \x20      ur-pitwall record --connect HOST[:PORT] --out F.urtel [--token T] [--seconds N] [--log-every S]\n\
         \x20      ur-pitwall pose --connect HOST[:PORT] --token T --pose X,Y,YAW\n\
         \x20      ur-pitwall info FILE...\n\
         common: --renderer wgpu|glow  --size WxH  --mu MU  --perf  --shot DELAY_S OUT.ppm [--exit]"
    );
    std::process::exit(2)
}

fn record(args: &[String]) -> Result<(), String> {
    let (mut addr, mut out, mut token, mut secs, mut log_every) =
        (None, None, String::new(), f64::INFINITY, 10u64);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--connect" => addr = it.next().cloned(),
            "--out" => out = it.next().cloned(),
            "--token" => token = it.next().cloned().unwrap_or_default(),
            "--seconds" => {
                secs = it
                    .next()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(f64::INFINITY)
            }
            "--log-every" => log_every = it.next().and_then(|v| v.parse().ok()).unwrap_or(10),
            _ => usage(),
        }
    }
    let (Some(addr), Some(out)) = (addr, out) else {
        usage()
    };
    let mut ages: Vec<f64> = Vec::new();
    let mut s = Source::Live(Box::new(Live::connect(&addr, &token, Some(&out))?));
    let mut store = Store::default();
    let t0 = Instant::now();
    eprintln!("[pitwall] recording {addr} to {out}");
    let mut last_log = Instant::now();
    while t0.elapsed().as_secs_f64() < secs {
        s.pump(&mut store);
        store.runs.iter_mut().for_each(|r| {
            // Headless: keep memory bounded, the file has everything.
            for c in r.cars.values_mut() {
                if c.frames.len() > 20_000 {
                    c.frames.drain(..10_000);
                    c.dist.drain(..10_000);
                }
                if c.stack.len() > 4_000 {
                    c.stack.drain(..2_000);
                }
                if c.obstacles.len() > 4_000 {
                    c.obstacles.drain(..2_000);
                }
            }
        });
        if let Some(st) = s.status() {
            let last = store
                .runs
                .first()
                .and_then(|r| r.cars.get("ego"))
                .and_then(|c| c.frames.last())
                .map(|f| f.t);
            if let (Some(now), Some(t)) = (st.car_now(), last) {
                ages.push(now - t);
            }
            if last_log.elapsed() > Duration::from_secs(log_every) {
                ages.sort_by(f64::total_cmp);
                let q = |p: f64| {
                    ages.get(((ages.len() as f64 - 1.0) * p).round() as usize)
                        .copied()
                        .unwrap_or(f64::NAN)
                        * 1000.0
                };
                eprintln!(
                    "[pitwall] t={:>5.0}s connected {} · rx {:.1} kB/s · rtt {} · frame age p50 {:.0} / p95 {:.0} / max {:.0} ms · car-side sent {} dropped {} ({:.1}%)",
                    t0.elapsed().as_secs_f64(),
                    st.connected,
                    st.rx_rate / 1000.0,
                    st.rtt.map_or("–".into(), |r| format!("{:.0} ms", r * 1000.0)),
                    q(0.5),
                    q(0.95),
                    q(1.0),
                    st.server.as_ref().map_or(0, |x| x.sent),
                    st.server.as_ref().map_or(0, |x| x.dropped),
                    st.drop_rate().unwrap_or(0.0) * 100.0
                );
                ages.clear();
                last_log = Instant::now();
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

/// Headless summary of recordings: duration, laps, passes (Frenet-gap sign flips while
/// close), state shares, share of time with an avoidance spline, command acks.
fn info(files: &[String]) -> Result<(), String> {
    for f in files {
        let mut st = Store::default();
        st.load_file(std::path::Path::new(f))?;
        let r = &st.runs[0];
        let t0 = r.t0();
        println!(
            "{f}\n  label {:?} · source {} · duration {:.1} s · track {}",
            r.label,
            r.source,
            r.duration(),
            r.track.as_ref().map_or("-", |t| t.name.as_str())
        );
        let laps: Vec<String> = r
            .laps("ego", f64::INFINITY)
            .iter()
            .map(|l| format!("{:.2}", l.1))
            .collect();
        println!("  ego laps [{}]", laps.join(", "));
        if let Some(o) = r.other("ego") {
            let g = store::gap_series(r, "ego", o, f64::NEG_INFINITY, f64::INFINITY);
            let ot = store::overtakes(&g, 10.0, 0.3);
            for (t, made) in &ot {
                println!(
                    "  {} at {:.1} s (epoch {:.1})",
                    if *made { "PASS" } else { "LOST" },
                    t - t0,
                    t
                );
            }
            let first_close = g.iter().find(|p| p.1 > 0.0 && p.1 < 3.0).map(|p| p.0 - t0);
            println!(
                "  first within 3 m behind: {}",
                first_close.map_or("-".into(), |x| format!("{x:.1} s"))
            );
        }
        if let Some(c) = r.cars.get("ego") {
            let n = c.stack.len().max(1) as f64;
            let mut shares: std::collections::BTreeMap<&str, usize> = Default::default();
            for s in &c.stack {
                *shares.entry(s.state.as_str()).or_default() += 1;
            }
            let sh: Vec<String> = shares
                .iter()
                .map(|(k, v)| format!("{k} {:.0}%", *v as f64 / n * 100.0))
                .collect();
            println!("  states: {}", sh.join(", "));
            let avoid = c.stack.iter().filter(|s| !s.avoid.is_empty()).count() as f64 / n;
            println!(
                "  avoidance spline present {:.1}% of stack frames",
                avoid * 100.0
            );
            let dt: Vec<f64> = c.frames.windows(2).map(|w| w[1].t - w[0].t).collect();
            if !dt.is_empty() {
                println!(
                    "  ego frames {} · mean rate {:.1} Hz",
                    c.frames.len(),
                    dt.len() as f64 / dt.iter().sum::<f64>()
                );
            }
        }
        if let Some(c) = r.cars.get("ego") {
            let mut names: Vec<String> = Vec::new();
            for m in &c.metrics {
                for (n, _) in &m.values {
                    if !names.contains(n) {
                        names.push(n.clone());
                    }
                }
            }
            for n in names {
                let mut v: Vec<f32> = c
                    .metrics
                    .iter()
                    .filter_map(|m| m.values.iter().find(|x| x.0 == n).map(|x| x.1))
                    .filter(|x| x.is_finite())
                    .collect();
                if v.is_empty() {
                    continue;
                }
                let (first, last) = (v[0], v[v.len() - 1]);
                v.sort_by(f32::total_cmp);
                println!("  metric {n}: n {} · first {first:.3} · median {:.3} · last {last:.3} · min {:.3} · max {:.3}", v.len(), v[v.len() / 2], v[0], v[v.len() - 1]);
            }
        }
        // Reverse episodes (stuck escape): consecutive ego frames with a negative speed
        // command; distance driven backwards, peak reverse speed, nearest opponent and on
        // which side (Frenet: behind = the opponent's s is smaller).
        if let Some(c) = r.cars.get("ego") {
            let opp = r.other("ego").and_then(|o| r.cars.get(o));
            let len = r.length();
            let mut eps: Vec<String> = Vec::new();
            let mut k = 0;
            while k < c.frames.len() {
                if c.frames[k].cmd_speed >= -0.05 {
                    k += 1;
                    continue;
                }
                let start = k;
                let (mut back, mut vmin, mut dmin, mut behind) =
                    (0.0f64, 0.0f32, f64::INFINITY, false);
                while k < c.frames.len() && c.frames[k].cmd_speed < -0.05 {
                    let f = &c.frames[k];
                    if k > start {
                        let dt = f.t - c.frames[k - 1].t;
                        if f.vx < 0.0 {
                            back += f64::from(-f.vx) * dt;
                        }
                    }
                    vmin = vmin.min(f.vx);
                    if let Some(o) = opp.and_then(|o| o.at(f.t)) {
                        let d = f64::from((o.x - f.x).hypot(o.y - f.y));
                        if d < dmin {
                            dmin = d;
                            behind = store::wrap_gap(f64::from(o.s - f.s), len) < 0.0;
                        }
                    }
                    k += 1;
                }
                let dur = c.frames[k - 1].t - c.frames[start].t;
                let opp_txt = if dmin.is_finite() {
                    format!(
                        "opp nearest {dmin:.1} m {}",
                        if behind { "behind" } else { "ahead" }
                    )
                } else {
                    "no opp".into()
                };
                eps.push(format!(
                    "{:.1}s dur {dur:.1}s back {back:.2} m vmin {vmin:.2} m/s {opp_txt}",
                    c.frames[start].t - t0
                ));
            }
            println!(
                "  reverse episodes {}{}",
                eps.len(),
                if eps.is_empty() {
                    String::new()
                } else {
                    format!(": {}", eps.join(" | "))
                }
            );
        }
        let inc = r.incidents("ego", f64::INFINITY);
        let crashes: Vec<String> = inc
            .iter()
            .filter_map(|(t, i)| match i {
                store::Incident::Crash(c) => Some(format!("{c}@{:.1}s", t - t0)),
                _ => None,
            })
            .collect();
        let respawns = inc
            .iter()
            .filter(|(_, i)| matches!(i, store::Incident::Respawn))
            .count();
        println!(
            "  crashes {} [{}] · respawns {respawns}",
            crashes.len(),
            crashes.join(", ")
        );
        for a in &r.acks {
            println!(
                "  ack id {} {} {}",
                a.id,
                if a.ok { "ACCEPTED" } else { "REJECTED" },
                a.message
            );
        }
        for e in r.events.iter().filter(|e| e.kind == "command") {
            println!("  event {:.1} s {}", e.t - t0, e.text);
        }
    }
    Ok(())
}

/// Headless: send one `SetInitialPose` and print the car's answer.
fn pose(args: &[String]) -> Result<(), String> {
    let (mut addr, mut token, mut p) = (None, String::new(), None);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--connect" => addr = it.next().cloned(),
            "--token" => token = it.next().cloned().unwrap_or_default(),
            "--pose" => {
                let v: Vec<f32> = it
                    .next()
                    .map(|s| s.split(',').filter_map(|x| x.parse().ok()).collect())
                    .unwrap_or_default();
                if v.len() == 3 {
                    p = Some([v[0], v[1], v[2]]);
                }
            }
            _ => usage(),
        }
    }
    let (Some(addr), Some(p)) = (addr, p) else {
        usage()
    };
    let mut c = ur_telemetry::client::Client::connect(ur_telemetry::client::ClientConfig {
        addr,
        name: "ur-pitwall pose".into(),
        token,
    });
    let t0 = Instant::now();
    while !c.status.lock().unwrap().connected {
        if t0.elapsed() > Duration::from_secs(10) {
            return Err(format!(
                "not connected: {}",
                c.status.lock().unwrap().last_error
            ));
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    let h = c.status.lock().unwrap().hello.clone();
    eprintln!(
        "[pitwall] connected; car commands {:?}, authenticated {}",
        h.as_ref().map(|h| h.commands.clone()),
        h.as_ref().is_some_and(|h| h.authenticated)
    );
    let id = c.command(ur_telemetry::Command::SetInitialPose {
        x: p[0],
        y: p[1],
        yaw: p[2],
        cov: [0.25, 0.25, 0.0685],
    });
    while t0.elapsed() < Duration::from_secs(15) {
        if let Ok(ur_telemetry::Msg::Ack(a)) = c.rx.recv_timeout(Duration::from_millis(200)) {
            if a.id == id {
                println!(
                    "{} {}",
                    if a.ok { "ACCEPTED" } else { "REJECTED" },
                    a.message
                );
                return Ok(());
            }
        }
    }
    Err("no answer from the car".into())
}

fn adapter_line(cc: &eframe::CreationContext<'_>) -> String {
    if let Some(rs) = &cc.wgpu_render_state {
        let i = rs.adapter.get_info();
        return format!("{} · {:?} · {}", i.name, i.backend, i.driver_info)
            .trim_end_matches(" · ")
            .to_string();
    }
    if let Some(gl) = &cc.gl {
        use eframe::glow::HasContext;
        // SAFETY: plain string queries on the current context.
        let (r, v) = unsafe {
            (
                gl.get_parameter_string(eframe::glow::RENDERER),
                gl.get_parameter_string(eframe::glow::VERSION),
            )
        };
        return format!("{r} · OpenGL {}", v.split_whitespace().next().unwrap_or(""));
    }
    "unknown renderer".into()
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        usage();
    }
    if args[0] == "record" {
        return record(&args[1..]);
    }
    if args[0] == "pose" {
        return pose(&args[1..]);
    }
    if args[0] == "info" {
        return info(&args[1..]);
    }
    let mut store = Store::default();
    let mut o = app::Options {
        tau: 0.0,
        playing: false,
        speed: 1.0,
        focus: 0,
        follow: false,
        mu: 1.0,
        shot: None,
        pose_demo: None,
    };
    let (mut connect, mut token, mut rec, mut files) = (None, String::new(), None, Vec::new());
    let mut renderer = std::env::var("PITWALL_RENDERER").unwrap_or_else(|_| "wgpu".into());
    let mut size = [1920.0f32, 1080.0];
    let mut perf = false;
    let mut it = args.iter().peekable();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--connect" => connect = it.next().cloned(),
            "--token" => token = it.next().cloned().unwrap_or_default(),
            "--record" => rec = it.next().cloned(),
            "--replay" => {}
            "--seek" => o.tau = it.next().and_then(|v| v.parse().ok()).unwrap_or(0.0),
            "--play" => o.playing = true,
            "--follow" => o.follow = true,
            "--speed" => o.speed = it.next().and_then(|v| v.parse().ok()).unwrap_or(1.0),
            "--focus" => o.focus = it.next().and_then(|v| v.parse().ok()).unwrap_or(0),
            "--mu" => o.mu = it.next().and_then(|v| v.parse().ok()).unwrap_or(1.0),
            "--renderer" => renderer = it.next().cloned().unwrap_or_else(|| usage()),
            "--size" => {
                let v = it.next().cloned().unwrap_or_else(|| usage());
                let (w, h) = v.split_once('x').unwrap_or_else(|| usage());
                size = [
                    w.parse().unwrap_or_else(|_| usage()),
                    h.parse().unwrap_or_else(|_| usage()),
                ];
            }
            "--shot" => {
                let d = it
                    .next()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or_else(|| usage());
                let p = it.next().cloned().unwrap_or_else(|| usage());
                let exit = it.peek().is_some_and(|n| *n == "--exit");
                if exit {
                    it.next();
                }
                o.shot = Some((d, p, exit));
            }
            "--pose-demo" => {
                // Test hook for screenshots: pre-fill the pose tool at X,Y,YAW after D s and confirm 3 s later.
                let v: Vec<f64> = it
                    .next()
                    .map(|s| s.split(',').filter_map(|x| x.parse().ok()).collect())
                    .unwrap_or_default();
                if v.len() == 4 {
                    o.pose_demo = Some(([v[0] as f32, v[1] as f32, v[2] as f32], v[3]));
                }
            }
            "--perf" => perf = true,
            "-h" | "--help" => usage(),
            f if !f.starts_with("--") => files.push(f.to_string()),
            _ => usage(),
        }
    }
    let source = match connect {
        Some(addr) => Source::Live(Box::new(Live::connect(&addr, &token, rec.as_deref())?)),
        None => {
            if files.is_empty() {
                usage();
            }
            for f in &files {
                store.load_file(std::path::Path::new(f))?;
            }
            if o.mu == 1.0 && store.runs.iter().any(|r| r.source == "bench") {
                o.mu = 1.0489; // the bench sim's tyre friction
            }
            Source::Replay
        }
    };

    let viewport = egui::ViewportBuilder::default()
        .with_title("UR Pitwall — Unicorn Racing")
        .with_app_id("ur-pitwall")
        .with_inner_size(size)
        .with_min_inner_size([1280.0, 720.0]);
    let viewport = match app::icon() {
        Some(i) => viewport.with_icon(std::sync::Arc::new(i)),
        None => viewport,
    };
    let wgpu_options = {
        let mut c = eframe::egui_wgpu::WgpuConfiguration::default();
        if let eframe::egui_wgpu::WgpuSetup::CreateNew(n) = &mut c.wgpu_setup {
            n.power_preference = eframe::wgpu::PowerPreference::HighPerformance;
        }
        // PITWALL_NOVSYNC=1: render as fast as possible (frame-time measurements).
        if std::env::var("PITWALL_NOVSYNC").is_ok_and(|v| v == "1") {
            c.surface.present_mode = eframe::wgpu::PresentMode::AutoNoVsync;
        }
        c
    };
    let order: Vec<eframe::Renderer> = if renderer == "glow" {
        vec![eframe::Renderer::Glow]
    } else {
        vec![eframe::Renderer::Wgpu, eframe::Renderer::Glow]
    };
    let state = std::cell::RefCell::new(Some((store, source, o)));
    let mut last_err = String::new();
    for r in order {
        let Some(st) = state.borrow_mut().take() else {
            break;
        };
        let options = eframe::NativeOptions {
            viewport: viewport.clone(),
            renderer: r,
            wgpu_options: wgpu_options.clone(),
            ..Default::default()
        };
        let slot = std::rc::Rc::new(std::cell::RefCell::new(Some(st)));
        let slot2 = slot.clone();
        let res = eframe::run_native(
            "ur-pitwall",
            options,
            Box::new(move |cc| {
                let adapter = adapter_line(cc);
                eprintln!("[pitwall] renderer {r:?}: {adapter}");
                let (store, source, o) = slot2.borrow_mut().take().expect("app state");
                let mut a = app::App::new(cc, store, source, o, adapter);
                if perf {
                    a.perf = Some(app::Perf::new());
                }
                Ok(Box::new(a))
            }),
        );
        match res {
            Ok(()) => return Ok(()),
            Err(e) => {
                last_err = e.to_string();
                eprintln!("[pitwall] renderer {r:?} failed: {e}");
                // The state is still in the slot if the app was never created.
                if let Some(st) = slot.borrow_mut().take() {
                    *state.borrow_mut() = Some(st);
                } else {
                    return Err(last_err);
                }
            }
        }
    }
    Err(last_err)
}
