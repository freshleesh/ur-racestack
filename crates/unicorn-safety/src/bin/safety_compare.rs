//! Prints the original mux and the gate side by side, as a markdown table.

use unicorn_safety::compare::{run_gate, run_original, Outcome, SCENARIOS};

fn stop(o: &Outcome) -> String {
    o.time_to_stop
        .map_or("never".to_owned(), |t| format!("{t:.2} s"))
}

fn main() {
    println!("| Scenario | Hazard | Before hazard (m/s) | Time to stop, original | Time to stop, gate | Peak speed, original | Peak speed, gate | Peak steer, original | Peak steer, gate | NaN outputs, original | NaN outputs, gate |");
    println!("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    for s in SCENARIOS {
        let (a, b) = (run_original(s), run_gate(s));
        println!(
            "| `{}` | {} | {:.2} / {:.2} | {} | {} | {:.2} | {:.2} | {:.2} | {:.2} | {} | {} |",
            s.name,
            s.hazard,
            a.before_hazard.speed,
            b.before_hazard.speed,
            stop(&a),
            stop(&b),
            a.max_speed,
            b.max_speed,
            a.max_steering,
            b.max_steering,
            a.non_finite_outputs,
            b.non_finite_outputs
        );
    }
}
