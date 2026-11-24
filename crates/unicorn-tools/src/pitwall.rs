//! One-line telemetry (`race_utils/pitwall`): the naming rules, a sink trait, and the recorder
//! monitor's arithmetic. Publishers belong to the node layer. The Qt RViz panel is not ported.

use std::collections::HashMap;

/// Where `log` and `event` go. The node layer implements this with publishers gated on a
/// subscriber, as `pitwall/__init__.py` and `src/pitwall.cpp` do.
pub trait Telemetry {
    fn log(&mut self, key: &str, value: f64);
    fn event(&mut self, name: &str);
}

/// A cheap no-op, as the original when no recorder is listening.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullTelemetry;

impl Telemetry for NullTelemetry {
    fn log(&mut self, _key: &str, _value: f64) {}
    fn event(&mut self, _name: &str) {}
}

/// Keeps everything, for tests and offline tools.
#[derive(Debug, Default, Clone)]
pub struct VecTelemetry {
    pub logs: Vec<(String, f64)>,
    pub events: Vec<String>,
}

impl Telemetry for VecTelemetry {
    fn log(&mut self, key: &str, value: f64) {
        self.logs.push((key.to_string(), value));
    }
    fn event(&mut self, name: &str) {
        self.events.push(name.to_string());
    }
}

/// `_sanitize` from the Python module. `c.isalnum()` accepts Unicode letters; the C++ version
/// tests bytes, so non-ASCII keys map differently there.
pub fn sanitize(key: &str) -> String {
    key.chars()
        .map(|c| {
            if c.is_alphanumeric() || c == '_' || c == '/' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// `_PREFIX` from the value of `PITWALL_TOPIC_PREFIX`.
pub fn topic_prefix(env: Option<&str>) -> String {
    let trimmed = env
        .filter(|e| !e.is_empty())
        .unwrap_or("/pitwall")
        .trim_end_matches('/');
    if trimmed.is_empty() {
        "/pitwall".to_string()
    } else {
        trimmed.to_string()
    }
}

pub fn scalar_topic(prefix: &str, key: &str) -> String {
    format!("{prefix}/{}", sanitize(key))
}

pub fn event_topic(prefix: &str) -> String {
    format!("{prefix}/events")
}

/// `_proc_cpu_rss`'s parsing: `(utime + stime ticks, rss pages)`. Whitespace-splitting `stat` is
/// the original's method, so a process name containing spaces shifts the fields.
pub fn parse_proc(stat: &str, statm: &str) -> Option<(u64, u64)> {
    let parts: Vec<&str> = stat.split_whitespace().collect();
    let cpu = parts.get(13)?.parse::<u64>().ok()? + parts.get(14)?.parse::<u64>().ok()?;
    let rss = statm.split_whitespace().nth(1)?.parse::<u64>().ok()?;
    Some((cpu, rss))
}

/// `MonitorNode._tick`'s bookkeeping.
#[derive(Debug, Clone, Default)]
pub struct RecorderMonitor {
    last: HashMap<i32, (u64, f64)>,
}

impl RecorderMonitor {
    /// `samples` is `(pid, cpu_ticks, rss_mb)` for the processes that could be read. Returns
    /// `(total cpu percent, total rss in MB)`.
    pub fn tick(&mut self, now: f64, clk_tck: f64, samples: &[(i32, u64, f64)]) -> (f64, f64) {
        let (mut cpu_pct, mut rss_mb) = (0.0, 0.0);
        for &(pid, cpu, rss) in samples {
            if let Some((prev_cpu, prev_t)) = self.last.insert(pid, (cpu, now)) {
                let dt = now - prev_t;
                if dt > 0.0 {
                    cpu_pct += 100.0 * (cpu as f64 - prev_cpu as f64) / clk_tck / dt;
                }
            }
            rss_mb += rss;
        }
        (cpu_pct, rss_mb)
    }
}

/// `_find_pids`: processes whose command line contains `needle`, excluding the monitor itself.
pub fn find_pids(needle: &str) -> Vec<i32> {
    let Ok(dir) = std::fs::read_dir("/proc") else {
        return Vec::new();
    };
    let mut pids = Vec::new();
    for entry in dir.flatten() {
        let Some(pid) = entry
            .file_name()
            .to_str()
            .and_then(|n| n.parse::<i32>().ok())
        else {
            continue;
        };
        let Ok(raw) = std::fs::read(entry.path().join("cmdline")) else {
            continue;
        };
        let cmd = String::from_utf8_lossy(&raw).replace('\0', " ");
        if cmd.contains(needle) && !cmd.contains("monitor_node") {
            pids.push(pid);
        }
    }
    pids
}

/// `_proc_cpu_rss` before the conversion to MB: `(cpu ticks, rss pages)`.
pub fn read_proc(pid: i32) -> Option<(u64, u64)> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let statm = std::fs::read_to_string(format!("/proc/{pid}/statm")).ok()?;
    parse_proc(&stat, &statm)
}

/// `os.getloadavg()[0]`.
pub fn load1() -> Option<f64> {
    std::fs::read_to_string("/proc/loadavg")
        .ok()?
        .split_whitespace()
        .next()?
        .parse()
        .ok()
}
