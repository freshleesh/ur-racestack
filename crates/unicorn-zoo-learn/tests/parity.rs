//! tract output equals PyTorch's for the same ONNX export and inputs
//! (fixture from `zoo/learn/make_test_fixture.py`).

use std::path::PathBuf;
use unicorn_zoo_learn::{Layout, OnnxPolicy, OnnxPolicyParams};

fn data(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

fn check(model: &str, layout: Layout, n_bins: usize, shape: &[usize], ins: &str, outs: &str) {
    let fx: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(data("parity.json")).unwrap()).unwrap();
    let p = OnnxPolicy::load(
        OnnxPolicyParams {
            model: data(model),
            layout,
            n_bins,
            range_clip: 10.0,
            v_min: 0.0,
            v_max: 8.0,
            s_max: 0.0,
        },
        "test",
    )
    .unwrap();
    let mut worst = 0.0f64;
    for (x, y) in fx[ins]
        .as_array()
        .unwrap()
        .iter()
        .zip(fx[outs].as_array().unwrap())
    {
        let x: Vec<f32> = x
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap() as f32)
            .collect();
        let got = p.run_raw(shape, &x).unwrap();
        for (g, w) in got.iter().zip(y.as_array().unwrap()) {
            worst = worst.max((f64::from(*g) - w.as_f64().unwrap()).abs());
        }
    }
    assert!(worst < 1e-5, "{model}: max |tract - torch| = {worst}");
}

#[test]
fn cnn_matches_pytorch() {
    check(
        "cnn.onnx",
        Layout::Scan1d,
        1080,
        &[1, 1, 1080],
        "cnn_in",
        "cnn_out",
    );
}

#[test]
fn mlp_matches_pytorch() {
    check("mlp.onnx", Layout::Mlp, 108, &[1, 110], "mlp_in", "mlp_out");
}
