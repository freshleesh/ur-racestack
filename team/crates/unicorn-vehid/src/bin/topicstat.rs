//! Message rate and size of topics over a bag, in time slices (which topic grows, which one stalls).
//!
//!     topicstat <bag> [--slice 10] <topic> [<topic> ...]

use std::collections::BTreeMap;
use std::path::PathBuf;
use unicorn_vehid::bag::{for_each, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let Some(bag) = a.first().map(PathBuf::from) else {
        eprintln!("usage: topicstat <bag> [--slice 10] <topic> ...");
        std::process::exit(2);
    };
    let slice = a.iter().position(|x| x == "--slice").and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f64>().ok()).unwrap_or(10.0);
    let topics: Vec<&str> = a[1..].iter().filter(|x| x.starts_with('/')).map(String::as_str).collect();
    // (topic, slice) -> (count, bytes, max bytes, max gap)
    let mut st: BTreeMap<(String, i64), (usize, usize, usize, f64)> = BTreeMap::new();
    // (topic, slice) -> receive delays (log time - header stamp) [ms], for messages with a header
    let mut lat: BTreeMap<(String, i64), Vec<f64>> = BTreeMap::new();
    let mut last: BTreeMap<String, f64> = BTreeMap::new();
    let mut t0 = None;
    for_each(&bag, &topics, |tp, t, m| {
        let t0 = *t0.get_or_insert(t);
        let k = ((t - t0) / slice) as i64;
        let gap = last.get(tp).map_or(0.0, |l| t - l);
        last.insert(tp.to_string(), t);
        let e = st.entry((tp.to_string(), k)).or_insert((0, 0, 0, 0.0));
        e.0 += 1;
        e.1 += m.len();
        e.2 = e.2.max(m.len());
        e.3 = e.3.max(gap);
        if let Some(ts) = Cdr::new(m).and_then(|mut c| c.header()) {
            if ts > 1e9 && (t - ts).abs() < 10.0 {
                lat.entry((tp.to_string(), k)).or_default().push((t - ts) * 1e3);
            }
        }
    })
    .unwrap_or_else(|e| {
        eprintln!("error: {e}");
        std::process::exit(1);
    });
    for tp in &topics {
        println!("{tp}\n   t [s]     Hz    mean kB   max kB   max gap ms   delay med / p99 / max ms");
        for ((_, k), (n, b, mx, g)) in st.iter().filter(|((t, _), _)| t == tp) {
            let dl = lat.get(&(tp.to_string(), *k)).map(|v| {
                let mut v = v.clone();
                v.sort_by(f64::total_cmp);
                format!("{:7.1} / {:6.1} / {:6.1}", v[v.len() / 2], v[(v.len() - 1) * 99 / 100], v[v.len() - 1])
            });
            println!("  {:6.0}  {:6.1}  {:8.1}  {:7.1}  {:8.0}   {}", *k as f64 * slice, *n as f64 / slice, *b as f64 / *n as f64 / 1e3, *mx as f64 / 1e3, g * 1e3, dl.unwrap_or_default());
        }
    }
}
