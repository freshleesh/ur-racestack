#!/usr/bin/env python3
"""Wheel odometry of the real 1111 runs recomputed from the recorded VESC state and servo
commands, as the stack's `vesc_ackermann/vesc_to_odom` computes `/vesc/odom`, with a chosen set
of gains (phase 2 of the real-car evaluation, 2026-11-14-real-car-config).

vesc_to_odom (stack, sensor/vesc/vesc_ackermann/src/vesc_to_odom.cpp), per `/vesc/sensors/core`
message: v = (erpm - offset) / speed_to_erpm_gain (|v| < 0.05 -> 0); steering angle
delta = (servo - steering_angle_to_servo_offset) / steering_angle_to_servo_gain with the LAST servo
command received; w = v tan(delta) / wheelbase; Euler step with the previous yaw; dt from the core
header stamps. The node ran before each bag started, so the recorded /vesc/odom starts with the core
stream; before the first servo command in the bag, the first recorded command is held backwards
(the car is at rest there in every run but spin_2, 1 sample). With the car's gains
(`--gains vesc_yaml`: -3447.54, 0.41, 0.5153, wheelbase 0.333) this reproduces the recorded
/vesc/odom bit for bit (checked on every run, `check` in the output index).

Gain sets:
- vesc_yaml: the car's vesc.yaml (what was recorded).
- sysid: the identified gains (HMCLab_Isaac62/sysid/out/vehicle_params.yaml, README section 4):
  ERPM per m/s per tire set (actuator_analysis.erpm_per_mps median: unsuffixed 3059.3, normal 3175.9,
  slick 3500.5), steering angle = 1.4622 (servo - 0.43939) (model.steering gain / servo_zero),
  wheelbase 0.33 (the model's geometry, with which the steering gain was identified), and the
  identified steering actuator: the servo command delayed by 54.5 ms, then a first-order lag of
  10.4 ms (model.steering delay / lag). `--no-delay` leaves the actuator out.

Output per run: <out>/<run>.csv with t (dataset time: header time - t_ref of the .usds, see
usds/index.json), x, y, yaw (base_link pose in the odometry frame), v, w; the same time window as
the .usds odometry (first scan - 0.5 s .. last scan + 0.5 s). Plus <out>/index.json.
"""
import argparse, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real1111_common as C  # noqa: E402

VESC_YAML = dict(speed_to_erpm_gain=-3447.54, speed_to_erpm_offset=0.0, servo_offset=0.41, servo_gain=0.5153,
                 wheelbase=0.333, delay_s=0.0, lag_s=0.0)
SYSID_ERPM_PER_MPS = {'tape': 3059.300987554486, 'normal': 3175.859502451188, 'slick': 3500.4658238483025}
SYSID_STEER = dict(gain_rad_per_unit=1.4621998911871759, servo_zero=0.4393866662033531, wheelbase=0.33,
                   delay_s=0.05452024601512832, lag_s=0.010410838203893678)


def gains_for(run, kind, no_delay):
    if kind == 'vesc_yaml':
        return dict(VESC_YAML)
    g = dict(speed_to_erpm_gain=-SYSID_ERPM_PER_MPS[C.tire_of(run)], speed_to_erpm_offset=0.0,
             servo_offset=SYSID_STEER['servo_zero'], servo_gain=1.0 / SYSID_STEER['gain_rad_per_unit'],
             wheelbase=SYSID_STEER['wheelbase'], delay_s=SYSID_STEER['delay_s'], lag_s=SYSID_STEER['lag_s'])
    if no_delay:
        g['delay_s'] = g['lag_s'] = 0.0
    return g


def vesc_to_odom(z, g):
    """Rows (t_header, x, y, yaw, v, w), one per core message once a servo command exists."""
    core, cth, ctb = z['core'], z['core_th'], z['core_tb']
    stb, sv = z['servo_tb'], z['servo'][:, 0]
    out = []
    x = y = yaw = 0.0
    last_t = None
    lag_state = None
    last_lag_t = None
    for i in range(len(cth)):
        # Last servo command received before this core message (bag receive times), as the node
        # holds it; with the identified actuator, the command that reaches the wheels `delay` later.
        j = np.searchsorted(stb, ctb[i] - g['delay_s'], side='right') - 1
        v = (core[i, 0] - g['speed_to_erpm_offset']) / g['speed_to_erpm_gain']
        if abs(v) < 0.05:
            v = 0.0
        # Before the first recorded command the node already held one from before the bag
        # started (the recorded /vesc/odom starts with the core stream): hold the first recorded
        # command backwards.
        servo = sv[max(j, 0)]
        d = (servo - g['servo_offset']) / g['servo_gain']
        if g['lag_s'] > 0:
            if lag_state is None:
                lag_state = d
            else:
                dt_l = cth[i] - last_lag_t
                lag_state += (1.0 - np.exp(-max(dt_l, 0.0) / g['lag_s'])) * (d - lag_state)
            last_lag_t = cth[i]
            d = lag_state
        w = v * np.tan(d) / g['wheelbase']
        if last_t is None:
            last_t = cth[i]
        dt = cth[i] - last_t
        x += v * np.cos(yaw) * dt
        y += v * np.sin(yaw) * dt
        yaw += w * dt
        last_t = cth[i]
        out.append((cth[i], x, y, yaw, v, w))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gains', choices=['vesc_yaml', 'sysid'], required=True)
    ap.add_argument('--no-delay', action='store_true')
    ap.add_argument('--out', required=True)
    ap.add_argument('--runs', nargs='*')
    a = ap.parse_args()
    with open(os.path.join(C.DATA, 'usds', 'index.json')) as f:
        idx = json.load(f)['runs']
    os.makedirs(a.out, exist_ok=True)
    summary = {}
    for run in a.runs or C.all_runs():
        z = np.load(os.path.join(C.RAW, run + '.npz'))
        g = gains_for(run, a.gains, a.no_delay)
        o = vesc_to_odom(z, g)
        t_ref = idx[run]['t_ref']
        t0 = idx[run]['t_first_scan'] + t_ref - 0.5
        t1 = idx[run]['t_last_scan'] + t_ref + 0.5
        keep = (o[:, 0] >= t0) & (o[:, 0] <= t1)
        rows = o[keep].copy()
        rows[:, 0] -= t_ref
        np.savetxt(os.path.join(a.out, run + '.csv'), rows, delimiter=',', fmt='%.9f',
                   header='t,x,y,yaw,v,w', comments='')
        # Check against the recorded /vesc/odom (bit-exact with the vesc_yaml gains).
        vo, vth = z['vodom'], z['vodom_th']
        k = np.searchsorted(o[:, 0], vth)
        ok = (k < len(o))
        ok[ok] &= np.abs(o[k[ok], 0] - vth[ok]) < 1e-9
        dv = float(np.max(np.abs(o[k[ok], 4] - vo[ok, 7]))) if ok.any() else float('nan')
        dw = float(np.max(np.abs(o[k[ok], 5] - vo[ok, 12]))) if ok.any() else float('nan')
        summary[run] = dict(tire=C.tire_of(run), gains=g, rows=int(keep.sum()),
                            check_vs_recorded=dict(n=int(ok.sum()), max_abs_dv=dv, max_abs_dw=dw))
        print(run, C.tire_of(run), int(keep.sum()), 'max |dv| %.3g |dw| %.3g vs recorded' % (dv, dw))
    with open(os.path.join(a.out, 'index.json'), 'w') as f:
        json.dump(dict(gains=a.gains, no_delay=a.no_delay, runs=summary), f, indent=1)


if __name__ == '__main__':
    main()
