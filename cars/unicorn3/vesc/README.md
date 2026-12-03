# unicorn3 VESC configuration

Exports from VESC Tool (motor and app configuration, XML), so a replaced or reset VESC can be set up the same way.

- Export before and after every change; commit both, with the date and what changed in the commit message.
- 2026-12-04 decision: app timeout 1 s -> 0.5 s. The drive gate normally sends zeros within 0.2 s, so this
  timeout only matters when the computer or the gate dies. Measured with `bench_test.py timeout` (was 1.29 s
  from the last command to a stopped wheel). Pending: the first battery session (FIRST_DRIVE.md, step 1).
