//! Text view of cartographer's `/read_metrics` (`stack_master/scripts/carto_metrics.py`).

use crate::numpy::py_repr;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bucket {
    pub bucket_boundary: f64,
    pub count: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Metric {
    pub labels: Vec<(String, String)>,
    pub value: f64,
    pub counts_by_bucket: Vec<Bucket>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct MetricFamily {
    pub name: String,
    pub metrics: Vec<Metric>,
}

fn find<'a>(families: &'a [MetricFamily], name: &str) -> Option<&'a MetricFamily> {
    families.iter().find(|f| f.name == name)
}

/// `dict(labels)`: the last duplicate key wins.
fn label<'a>(m: &'a Metric, key: &str) -> Option<&'a str> {
    m.labels
        .iter()
        .rev()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v.as_str())
}

fn matching<'a>(family: &'a MetricFamily, want: &[(&str, &str)]) -> Option<&'a Metric> {
    family
        .metrics
        .iter()
        .find(|m| want.iter().all(|(k, v)| label(m, k) == Some(v)))
}

pub fn metric_value(family: Option<&MetricFamily>, want: &[(&str, &str)]) -> Option<f64> {
    matching(family?, want).map(|m| m.value)
}

pub fn histogram_line(family: Option<&MetricFamily>, want: &[(&str, &str)]) -> String {
    let Some(m) = family.and_then(|f| matching(f, want)) else {
        return "n/a".into();
    };
    let mut parts = Vec::new();
    let mut prev = 0.0;
    let mut total: i64 = 0;
    for b in &m.counts_by_bucket {
        if b.count > 0.0 {
            let hi = if b.bucket_boundary == f64::INFINITY {
                "inf".to_string()
            } else {
                format!("{:.2}", b.bucket_boundary)
            };
            parts.push(format!("{prev:.2}-{hi}:{}", b.count as i64));
            total += b.count as i64;
        }
        prev = b.bucket_boundary;
    }
    let body = if parts.is_empty() {
        "-".to_string()
    } else {
        parts.join("  ")
    };
    format!("total {total} | {body}")
}

fn opt(v: Option<f64>) -> String {
    v.map_or_else(|| "None".to_string(), py_repr)
}

fn count_or_unknown(v: Option<f64>) -> String {
    v.map_or_else(|| "?".to_string(), |x| (x as i64).to_string())
}

/// Python's `x or 0`: a missing or zero value becomes zero.
fn or_zero(v: Option<f64>) -> f64 {
    v.unwrap_or(0.0)
}

/// The body of `snapshot` after a successful service call. `clock` is `time.strftime("%H:%M:%S")`.
pub fn snapshot_text(fam: &[MetricFamily], clock: &str) -> String {
    let pg_con = find(fam, "mapping_2d_pose_graph_constraints");
    let cb_con = find(fam, "mapping_constraints_constraint_builder_2d_constraints");
    let cb_scores = find(fam, "mapping_constraints_constraint_builder_2d_scores");
    let cb_queue = find(
        fam,
        "mapping_constraints_constraint_builder_2d_queue_length",
    );
    let submaps = find(fam, "mapping_2d_pose_graph_submaps");
    let wq_size = find(fam, "mapping_2d_pose_graph_work_queue_size");
    let wq_delay = find(fam, "mapping_2d_pose_graph_work_queue_delay");
    let rt_ratio = find(fam, "mapping_2d_local_trajectory_builder_real_time_ratio");
    let latency = find(fam, "mapping_2d_local_trajectory_builder_latency");

    let diff = metric_value(pg_con, &[("trajectory", "different")]);
    let same = metric_value(pg_con, &[("trajectory", "same")]);
    let l_s = or_zero(metric_value(
        cb_con,
        &[("search_region", "local"), ("matcher", "searched")],
    ));
    let l_f = or_zero(metric_value(
        cb_con,
        &[("search_region", "local"), ("matcher", "found")],
    ));
    let g_s = or_zero(metric_value(
        cb_con,
        &[("search_region", "global"), ("matcher", "searched")],
    ));
    let g_f = or_zero(metric_value(
        cb_con,
        &[("search_region", "global"), ("matcher", "found")],
    ));
    let l_pct = if l_s != 0.0 {
        format!("{:.1}%", 100.0 * l_f / l_s)
    } else {
        "-".to_string()
    };
    let global_note = if g_s != 0.0 {
        "   <-- should be 0 (ratio 0.0)"
    } else {
        ""
    };

    [
        format!("[{clock}] cartographer matching health"),
        format!(
            "  constraints in graph : frozen-map(diff traj) {}   loop-closure(same traj) {}",
            count_or_unknown(diff),
            count_or_unknown(same)
        ),
        format!(
            "  local search         : found {} / searched {}  ({l_pct})",
            l_f as i64, l_s as i64
        ),
        format!(
            "  global search        : found {} / searched {}{global_note}",
            g_f as i64, g_s as i64
        ),
        format!(
            "  accepted score dist  : {}",
            histogram_line(cb_scores, &[("search_region", "local")])
        ),
        format!(
            "  submaps              : active {}, frozen {}",
            opt(metric_value(submaps, &[("state", "active")])),
            opt(metric_value(submaps, &[("state", "frozen")]))
        ),
        format!(
            "  matcher queue        : {} pending",
            opt(metric_value(cb_queue, &[]))
        ),
        format!(
            "  backend queue        : size {}, delay {} s",
            opt(metric_value(wq_size, &[])),
            opt(metric_value(wq_delay, &[]))
        ),
        format!(
            "  frontend rt ratio    : {}   (batch wall time {} s)",
            opt(metric_value(rt_ratio, &[])),
            opt(metric_value(latency, &[]))
        ),
    ]
    .join("\n")
}
