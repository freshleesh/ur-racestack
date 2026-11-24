#![allow(dead_code)]
use serde_json::Value;
use std::path::{Path, PathBuf};
use unicorn_core::{GlobalWaypoints, Wpnt};

pub fn manifest() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

pub fn stack_root() -> PathBuf {
    manifest().join("../../../unicorn-racing-stack")
}

pub fn fixture(name: &str) -> Value {
    let path = manifest().join(format!("../../baseline/fixtures/tools_{name}.json"));
    let bytes = std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run baseline/gen_tools_fixtures.py",
            path.display()
        )
    });
    serde_json::from_slice(&bytes).unwrap()
}

/// A number, or the strings `clean()` in the generator writes for non-finite values.
pub fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap(),
        Value::String(s) if s == "nan" => f64::NAN,
        Value::String(s) if s == "inf" => f64::INFINITY,
        Value::String(s) if s == "-inf" => f64::NEG_INFINITY,
        Value::Null => f64::NAN,
        other => panic!("not a number: {other}"),
    }
}

pub fn nums(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(num).collect()
}

pub fn ints(v: &Value) -> Vec<i32> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_i64().unwrap() as i32)
        .collect()
}

/// Same value, counting NaN as equal to NaN, within `tol`.
pub fn close(a: f64, b: f64, tol: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= tol
}

#[track_caller]
pub fn assert_close(a: f64, b: f64, tol: f64, what: &str) {
    assert!(close(a, b, tol), "{what}: {a} vs {b} (tol {tol})");
}

/// Largest absolute difference, asserting it stays under `tol`.
#[track_caller]
pub fn max_err(a: &[f64], b: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(a.len(), b.len(), "{what}: lengths");
    let mut worst = 0.0_f64;
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert!(close(*x, *y, tol), "{what}[{i}]: {x} vs {y} (tol {tol})");
        if !x.is_nan() {
            worst = worst.max((x - y).abs());
        }
    }
    worst
}

pub fn map_waypoints() -> GlobalWaypoints {
    GlobalWaypoints::load(stack_root().join("stack_master/maps/f/global_waypoints.json")).unwrap()
}

pub fn map_file(name: &str) -> PathBuf {
    stack_root().join("stack_master/maps/f").join(name)
}

pub fn read_map_text(path: &Path) -> String {
    std::fs::read_to_string(path).unwrap()
}

pub fn iqp() -> Vec<Wpnt> {
    map_waypoints().iqp
}
