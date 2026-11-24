//! Writes a SYNTHETIC replay with driver metrics and safety-filter events, for checking the
//! viewer before real unicorn-next replays exist. It copies a bench replay and derives
//! plausible values from the cars' Frenet coordinates; nothing here comes from a real driver.
//!
//! cargo run --release -p ur-telemetry --example synth_metrics -- IN.urtel OUT.urtel

use ur_telemetry::file::{read_file, Writer};
use ur_telemetry::{CarState, Event, Metrics, Msg};

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (inp, out) = (&args[0], &args[1]);
    let msgs = read_file(std::path::Path::new(inp))?;
    let len = msgs
        .iter()
        .find_map(|m| {
            if let Msg::Track(t) = m {
                Some(t.length)
            } else {
                None
            }
        })
        .unwrap_or(1.0);
    let wrap = |d: f32| {
        let mut g = d % len;
        if g > len / 2.0 {
            g -= len;
        } else if g <= -len / 2.0 {
            g += len;
        }
        g
    };
    let mut w = Writer::create(std::path::Path::new(out))?;
    let (mut ego, mut opp): (Option<CarState>, Option<CarState>) = (None, None);
    let mut active = false;
    for m in msgs {
        match m {
            Msg::Meta(mut meta) => {
                meta.label = format!("SYNTHETIC metrics demo · {}", meta.label);
                meta.info =
                    serde_json::json!({"driver": "next (SYNTHETIC metrics)", "synthetic": true})
                        .to_string();
                w.write(&Msg::Meta(meta))?;
            }
            Msg::Car(c) => {
                if c.car == "ego" {
                    ego = Some(c.clone());
                } else {
                    opp = Some(c.clone());
                }
                w.write(&Msg::Car(c))?;
            }
            Msg::Stack(mut st) if st.car == "ego" => {
                let (Some(e), Some(o)) = (&ego, &opp) else {
                    w.write(&Msg::Stack(st))?;
                    continue;
                };
                let gap = wrap(o.s - e.s);
                let closing = (e.speed() - o.speed()).max(0.2);
                let amount = if gap > 0.0 {
                    ((2.5 - gap) / 1.5).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let now = amount > 0.01;
                st.state = if now {
                    format!(
                        "NEXT|FILTER dv={:.1} ds={:.2}",
                        amount * e.speed(),
                        (2.5 - gap).max(0.0)
                    )
                } else {
                    "NEXT".into()
                };
                if now && !active {
                    w.write(&Msg::Event(Event {
                        t: st.t,
                        car: "ego".into(),
                        kind: "filter".into(),
                        text: format!("safety filter: braking for the opponent {gap:.1} m ahead"),
                        value: Some(f64::from(amount)),
                    }))?;
                }
                active = now;
                w.write(&Msg::Metrics(Metrics {
                    t: st.t,
                    car: "ego".into(),
                    values: vec![
                        ("filter_amount".into(), amount),
                        ("gap_to_opp_m".into(), gap),
                        ("d_target".into(), e.d + 0.3 * amount),
                        ("plan_arrival_s".into(), (gap.abs() / closing).min(20.0)),
                        ("v_plan_end".into(), e.speed() * (1.0 - 0.5 * amount)),
                    ],
                }))?;
                w.write(&Msg::Stack(st))?;
            }
            other => w.write(&other)?,
        }
    }
    w.flush()
}
