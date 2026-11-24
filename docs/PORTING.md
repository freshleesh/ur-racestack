# Porting rules

Every crate that replaces Python or C++ code follows these rules.

## Layout

- `crates/<name>/` holds ROS-free Rust. It must not depend on ROS. Thin ROS 2 nodes come later and
  wrap these crates, so give each original node a struct with typed inputs and outputs: callbacks
  become methods, timer bodies become `step()`.
- Use `unicorn_core` for shared code: `math` (NumPy-semantics helpers), `spline::CubicSpline`
  (`scipy.interpolate.CubicSpline` with not-a-knot), `FrenetConverter`, `Wpnt`, and `msgs`
  (`f110_msgs` equivalents). If something is missing there, add a new file to your own crate rather
  than editing `unicorn-core` or `unicorn-sim`; report it so it can be moved later.
- Leave out only debug markers and matplotlib plots, and list what you left out in your report.
- Do not modify anything under `unicorn-racing-stack/` or `creating_autonomous_car/`. They are the
  comparison baseline.

## Faithfulness

- Parameters keep their original names and defaults; read them from the original yaml files when
  they exist.
- Check behaviour against the original. For each ported algorithm, write
  `baseline/gen_<crate>_fixtures.py`, which runs the ORIGINAL Python function (stub `rclpy` and the
  message modules with `sys.modules`, as `baseline/run_closed_loop.py` does), and a Rust test that
  reads the fixture from `baseline/fixtures/`. Use inputs that reach real branches, including edge
  cases. Use the interpreter `baseline/.env/bin/python`, which has numpy, scipy, numba, sklearn,
  skimage, casadi, quadprog, filterpy, trajectory_planning_helpers.
- Keep NumPy semantics where the logic relies on them. `f64::clamp` panics when `lo > hi` or a bound
  is NaN, while `np.clip` does not; use `math::np_clip`. Python `%` differs from Rust `%` for negative
  values; use `math::py_mod`. Python's `max`/`min` treat NaN differently from `f64::max`/`min`. A
  window slice past the end of an array truncates in Python and panics in Rust.
- When a port uses a different numerical method (for example a Rust QP solver in place of scipy's
  SLSQP), compare solutions against the original with a stated tolerance and say so in the report.

## Bugs in the original

Keep the original's behaviour by default so parity tests stay meaningful, and record the bug in your
report with the file and line. Fix it only if it would crash or panic the Rust port, or if the fix
does not change results for valid inputs; record that as well. The user decides on behaviour changes.

## Robustness

- Library code must not panic on bad external input (messages, files, parameters). Return `Result`,
  or `Option` where absence is normal. `expect`/`unwrap` are fine only for invariants with a stated
  reason.
- No `unsafe` unless a measurement justifies it, and report it if used.
- No allocation inside per-tick loops where a reusable buffer is easy.

## Building

- Build only your own crate, with your own target directory so parallel builds do not block:
  `CARGO_TARGET_DIR=target/<crate> cargo test --release -p <crate>` (cargo is at `~/.cargo/bin`).
- The workspace includes `crates/*` automatically. Add dependencies to your crate's `Cargo.toml`,
  using `workspace = true` for those listed in the root manifest. Do not edit the root `Cargo.toml`.
- `cargo clippy -p <crate>` should be clean and `cargo fmt` applied to your crate only.
- Do not run git commands; nothing is to be committed.

## Report

Write `docs/reports/<crate>.md` with exactly these sections:

1. **Ported**: table of original file → Rust module, with original line counts.
2. **Not ported**: what was left out and why (including anything you could not finish).
3. **Verification**: what was compared against the original, on what inputs, with the measured
   tolerance. State plainly anything that is unverified.
4. **Measured improvements**: only numbers you measured on this machine, with the command that
   reproduces them and the same inputs on both sides. Run with `taskset -c <core>` and repeat so noise
   is visible. If the Rust version is not better on some metric, say so. Do not write any number you
   did not measure, and do not count a change as an improvement unless you can point to its evidence.
5. **Bugs found in the original**: file:line, the problem, the concrete failing input if you have one,
   and whether it was preserved or fixed.
6. **Follow-ups for the ROS 2 node layer**: topics, QoS, parameters, and timer rates of each node, so
   the node can be written without re-reading the Python.

## Float parsing and Cargo feature unification (added 2026-11-08)

`serde_json` is declared with `float_roundtrip` in the workspace `Cargo.toml` and in `ros/Cargo.toml`. Without it, decimal floats are
parsed up to 1 ulp off. The feature is also unified across the whole build graph. So when another crate in the build (stage-2 zoo:
clarabel) enabled it, `unicorn-stack`'s race results changed depending on which packages were built together. The chaotic race
scenario turns 1 ulp into a different trajectory hash. `float_roundtrip` parses exactly, as Python's `json` does.

The rule: any dependency feature that changes numeric results must be fixed at the workspace level, not left to
whichever crate happens to pull it in. Check with `cargo tree -e features` when adding a dependency.
