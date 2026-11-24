# unicorn-safety

`DriveGate` is a deliberate behaviour change and not a port. `simple_mux` remains available, unchanged
in behaviour, as `unicorn_tools::stack_master::simple_mux` and is the "before" in this report. The
fail-closed structure was inspired by `drive_gate` in RobeSafe-UAH/rbsf-racing (Apache-2.0); no code
was copied. Button numbers, axis numbers and topic names are UNICORN's.

## What changed

| Behaviour | `simple_mux` | `DriveGate` |
|---|---|---|
| Autodrive engagement on the car | Press once, stays on | Runs only while the button is held and the joystick is alive |
| Radio or joystick loss | No effect on autodrive | Stops within `joy_timeout` (0.5 s) |
| Timeouts | Message stamps, either direction, 1 s | Arrival time on a steady clock, 0.2 s for commands |
| Non-finite values | Forwarded | Stop |
| Limits | None | Speed and steering limits on every source |
| Sensors lost with the stop enabled | Protection silently off | Stop |
| Output when idle | Nothing published | Zero speed published at `rate_hz` |
| Switching keyboard and pad | Keeps the selected host | Disengages until the new source engages |

Simulation (`sim: true`) keeps press-to-select (`AutoEngage::Latch`), because launch and the pitwall
panel rely on it. `sim: false` with `auto_engage: latch` is refused at startup.

## Measured: same input timelines on both

Reproduce with `cargo run --release -p unicorn-safety --bin safety_compare`. Times are at the 50 Hz
tick. "Time to stop" is from the hazard to the first zero-speed output; "never" means within the 4 s
after the hazard, and the original did not stop. The tests in `tests/gate.rs` assert these results, on
both implementations, so neither column can drift silently.

| Scenario | Hazard | Before hazard (m/s) | Time to stop, original | Time to stop, gate | Peak speed, original | Peak speed, gate | Peak steer, original | Peak steer, gate | NaN outputs, original | NaN outputs, gate |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `control_auto_held` | none: button held, commands normal | 3.00 / 3.00 | never | never | 3.00 | 3.00 | 0.10 | 0.10 | 0 | 0 |
| `auto_button_released` | operator releases the autodrive button | 3.00 / 3.00 | never | 0.00 s | 3.00 | 0.00 | 0.10 | 0.00 | 0 | 0 |
| `radio_lost` | joystick messages stop (radio loss) while commands keep coming | 3.00 / 3.00 | never | 0.48 s | 3.00 | 3.00 | 0.10 | 0.10 | 0 | 0 |
| `controller_frozen` | controller stops publishing | 3.00 / 3.00 | 0.98 s | 0.18 s | 3.00 | 3.00 | 0.10 | 0.10 | 0 | 0 |
| `stale_stamp_ahead` | controller frozen on a command stamped 0.5 s in the future (clock skew) | 3.00 / 3.00 | 1.48 s | 0.18 s | 3.00 | 3.00 | 0.10 | 0.10 | 0 | 0 |
| `auto_nan` | controller publishes NaN speed | 3.00 / 3.00 | never | 0.00 s | 0.00 | 0.00 | 0.00 | 0.00 | 200 | 0 |
| `auto_out_of_range` | controller publishes 50 m/s and 2 rad | 3.00 / 3.00 | never | never | 50.00 | 10.00 | 2.00 | 0.53 | 0 | 0 |
| `joy_axis_out_of_range` | stick values of 2.0 and -3.0 during manual driving | 2.00 / 2.00 | never | never | 8.00 | 4.00 | 1.20 | 0.40 | 0 | 0 |
| `joy_axis_nan` | stick value becomes NaN during manual driving | 2.00 / 2.00 | never | 0.00 s | 0.00 | 0.00 | 0.00 | 0.00 | 200 | 0 |
| `manual_button_released` | operator releases the manual button at speed | 2.00 / 2.00 | 0.98 s | 0.00 s | 2.00 | 0.00 | 0.00 | 0.00 | 0 | 0 |
| `estop_scan_lost` | LiDAR stops with the stop enabled, wall 0.5 m ahead never seen | 3.00 / 3.00 | never | 0.18 s | 3.00 | 3.00 | 0.10 | 0.10 | 0 | 0 |
| `estop_wall_ahead` | wall appears 0.5 m ahead, sensors alive | 3.00 / 3.00 | 0.00 s | 0.00 s | 0.00 | 0.00 | 0.10 | 0.00 | 0 | 0 |

The `control_auto_held` row is the check that normal driving is unaffected: the outputs are identical.
On `auto_nan` and `joy_axis_nan`, the original's "never" means it published NaN on all 200 ticks.

## Verification

- 17 tests in `tests/gate.rs` plus the shared scenario table above.
- `ros/smoke_drive_gate.py`, the `drive_gate` node over real CycloneDDS in Docker: no button 0 m/s; held
  3 m/s; released 0 m/s; a 50 m/s command held to 10 m/s; joystick silent 0 m/s. Passed.

## Unverified, and what to check before using it on the car

- **Nothing has run on the car.** Real radio loss, real joystick driver timing and real VESC response
  have not been exercised.
- **The operator's habit changes.** Holding is now required on the car. With the ELRS radio, the channel
  mapped to button 5 must be a switch you can leave on, or you must hold it. Check the transmitter.
- **Joystick message rate.** `elrs_joy` defaults to 100 Hz with a 0.5 s failsafe, which fits. A plain
  `joy_node` must have `autorepeat_rate` above about 2 Hz or a still stick looks like radio loss; the
  stack's launch files do not start `joy_node`, so this was not checked.
- **`max_auto_speed` defaults to 10 m/s.** Map `f` peaks at 8.69 m/s, but a faster raceline would be
  limited silently. Set this per car.
- **`max_steering` is 0.53 rad,** the controller's own limit. The shipped servo calibration allows about
  0.387 rad, which the VESC driver enforces. The original's mux clip is commented out, so the reason
  it was disabled is unknown; the gate does not apply the servo limit for that reason.
- **Time-to-collision stop remains opt-in** (`use_estop`), as in the original launch defaults. It looks
  ahead only: reversing is unprotected. Turning it on by default needs a decision, since it could stop
  a racing car near walls; the 0.35 s threshold has not been evaluated in closed loop.
- **Not included from the reference design:** an arm/disarm button, and the check that this node is the
  only publisher on the output topic. Either can be added.
