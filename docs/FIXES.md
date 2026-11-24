# Applying fixes to the ported stack

The ports reproduce the originals, bugs included. This phase fixes selected bugs without losing that
reference.

## Rules

- **Every behaviour change is a flag named `fix_<what>`, default `false`,** in the crate's params
  struct. With all flags off, the crate behaves exactly as before: parity tests must pass unchanged.
  Do not edit a parity test or a fixture. Each flag is also a ROS parameter of the same name in the
  node, read at startup.
- **Each fix has a test showing the failing input from the report misbehaving with the flag off and
  behaving correctly with it on.** Keep the fix minimal: fix the recorded defect, not nearby style.
- **Say what the fix cannot be sure of.** Many of these change racing behaviour, and whether it is
  better is only known from closed-loop measurement.
- Do not edit `crates/unicorn-stack`, `ros/launch`, or originals. The `race` scenario flags are wired by
  `integration-race` afterwards, so list your flags clearly: name, struct path, how to set it.
- Measure what you can in your own crate with the same inputs on both settings. Do not call something an
  improvement without a number or a concrete failing input that now passes. If a fix makes something
  worse or has a cost, say so.
- Use `cargo test`, `fmt` and `clippy` on your crate; rebuild your node with `docker/run.sh ros/build.sh
  --bin <name>`. The machine is heavily loaded by an unrelated job, so timing numbers need care.

## Report

Append `## 8. Fixes` to your crate's report: table of flag, defect (file:line of the original), what
changed, test, measured before and after, and known risk. Final message: the same table plus the list
of flags, and anything you decided not to fix and why.
