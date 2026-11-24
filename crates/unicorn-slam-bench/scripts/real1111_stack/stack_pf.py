#!/usr/bin/env python3
"""Runs the ORIGINAL stack particle filter (unicorn-racing-stack/state_estimation/particle_filter,
read only) offline on one real 1111 run, through its own callbacks: ROS is stubbed
(unicorn-rs/baseline/ros_stubs.py), the ray caster is the stack's own range_libc (pybind11 build of
race_utils/raycaster/range_libc in unicorn-rs/baseline/.range_libc, method 'rm' as pf.yaml asks).

As on the car (stack_master/launch/localization.launch.xml, localization:=pf): parameters from
stack_master/config/pf.yaml + config/CAR/vehicle_config.yaml, odometry /vesc/odom (twist.linear.x,
twist.angular.z), raw /scan (header stamp as recorded, every beam as recorded), map served like
nav2_map_server (trinary), initial pose through /initialpose (initialize_particles_pose: 0.5 m /
0.4 rad spread). Messages are handed over in recorded arrival (bag) order; every scan is processed
(the car drops scans when the filter is slower than 40 Hz). base_link->laser for /pf/pose/odom is the
car's TF (0.27, 0, 0).

Options: --skip-masked (variant, NOT the original code path): beams of the phase-1 floor band
(bearing -45..90 deg, range < 5 m) are left out of the sensor model, like unicorn-pf's fix_pf_skip_nan.
--map-yaml Y --align A.json: run on another map (e.g. the Cartographer-rendered grid the car's map_server
serves) whose frame is A's 'glim_from_carto' away from the GT frame: the initial pose is moved into that
frame; the outputs stay in it (to_phase1_csv.py pf --align A.json moves them back).

    stack_pf.py --run slow_1 --seed 1 --out DIR [--skip-masked]
Writes DIR/<run>.npz: scan_th, laser (inferred_pose: the laser pose, x y theta), base (/pf/pose/odom),
cb_s (wall time of lidarCB), and DIR/<run>.json.
"""
import argparse
import array
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BASELINE = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'baseline'))
sys.path.insert(0, BASELINE)
import ros_stubs  # noqa: E402
from ros_stubs import URS, Msg  # noqa: E402

ros_stubs.install()
import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, os.path.join(URS, 'state_estimation', 'particle_filter'))
from particle_filter import particle_filter as pfm  # noqa: E402

DATA = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'data'))
INPUTS = os.path.join(DATA, 'real_1111', 'phase2_stack', 'inputs')
MAP_YAML = os.path.join(DATA, 'maps', 'kd_1111_v1_real', 'kd_1111_v1_real.yaml')
CAR_LASER_IN_BASE = (0.27, 0.0, 0.0)   # stack_master/config/CAR/static_transforms.yaml
FLOOR_BEARING_DEG = (-45.0, 90.0)
FLOOR_RANGE_M = 5.0


def params():
    p = dict(yaml.safe_load(open(os.path.join(URS, 'stack_master/config/pf.yaml')))['particle_filter']['ros__parameters'])
    v = yaml.safe_load(open(os.path.join(URS, 'stack_master/config/CAR/vehicle_config.yaml')))['/**']['ros__parameters']
    p.update(v)   # the launch file loads pf.yaml, then vehicle_config.yaml
    return p


class SkipMaskedPF(pfm.ParticleFiler):
    """Variant: NaN beams are left out of the sensor model (angles and buffers follow per scan)."""

    def sensor_model(self, proposal_dist, obs, weights):
        ok = np.isfinite(obs)
        if ok.all():
            return super().sensor_model(proposal_dist, obs, weights)
        angles = self.downsampled_angles[ok]
        n = int(ok.sum())
        queries = np.ascontiguousarray(proposal_dist, dtype=np.float32)
        ranges = np.zeros(n * self.MAX_PARTICLES, dtype=np.float32)
        self.range_method.calc_range_repeat_angles(queries, angles, ranges)
        self.range_method.eval_sensor_model(np.ascontiguousarray(obs[ok]), ranges, self.weights, n, self.MAX_PARTICLES)
        np.power(self.weights, self.INV_SQUASH_FACTOR, self.weights)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', required=True)
    ap.add_argument('--skip-masked', action='store_true')
    ap.add_argument('--max-scans', type=int, default=0)
    ap.add_argument('--map-yaml', default=MAP_YAML)
    ap.add_argument('--align', default='')
    a = ap.parse_args()
    d = np.load(os.path.join(INPUTS, a.run + '.npz'))
    init = json.load(open(os.path.join(INPUTS, 'init.json')))['runs'][a.run]
    amin, amax, ainc, rmin, rmax, tinc, tscan = [float(x) for x in d['scan_meta']]
    ranges = d['ranges']
    nb = ranges.shape[1]
    if a.skip_masked:
        brg = np.degrees(amin + ainc * np.arange(nb))
        band = (brg >= FLOOR_BEARING_DEG[0]) & (brg <= FLOOR_BEARING_DEG[1])
        ranges = ranges.copy()
        ranges[(ranges < FLOOR_RANGE_M) & band[None, :]] = np.nan

    p = params()
    ros_stubs.PARAMS = p
    ros_stubs.MAP_MESSAGE = ros_stubs.load_map_message(a.map_yaml)
    ros_stubs.TfBuffer.transform = CAR_LASER_IN_BASE
    np.random.seed(a.seed)
    t_build = time.perf_counter()
    pf = (SkipMaskedPF if a.skip_masked else pfm.ParticleFiler)()
    t_build = time.perf_counter() - t_build
    x, y, th = init['pf']['laser']
    if a.align:
        # GT frame -> map frame: p_map = inv(T) * p_gt, T = glim_from_carto (x, y, yaw)
        tx, ty, tth = json.load(open(a.align))['glim_from_carto']
        c, s_ = math.cos(tth), math.sin(tth)
        dx, dy = x - tx, y - ty
        x, y, th = c * dx + s_ * dy, -s_ * dx + c * dy, th - tth
    pf.initialize_particles_pose(Msg(position=Msg(x=x, y=y), orientation=Msg(x=0.0, y=0.0, z=math.sin(th / 2), w=math.cos(th / 2))))

    # events in arrival (bag) order: (t_bag, kind, index); odometry first on ties
    n = len(d['scan_th']) if not a.max_scans else min(a.max_scans, len(d['scan_th']))
    ev = [(float(t), 0, i) for i, t in enumerate(d['odom_tb'])] + [(float(d['scan_tb'][i]), 1, i) for i in range(n)]
    ev.sort()
    odom = d['odom']
    pub = pf.pubs['/pf/pose/odom']
    laser, base, cb_s = np.full((n, 3), np.nan), np.full((n, 3), np.nan), np.zeros(n)
    for _, kind, i in ev:
        if kind == 0:
            pf.odomCB(Msg(twist=Msg(twist=Msg(linear=Msg(x=float(odom[i, 3])), angular=Msg(z=float(odom[i, 4]))))))
            continue
        msg = Msg(angle_min=amin, angle_max=amax, range_min=rmin, range_max=rmax,
                  ranges=array.array('f', ranges[i].tobytes()), header=Msg(stamp=ros_stubs.Stamp(float(d['scan_th'][i]))))
        t0 = time.perf_counter()
        pf.lidarCB(msg)
        cb_s[i] = time.perf_counter() - t0
        laser[i] = pf.inferred_pose
        m = pub.msgs[-1]
        pub.msgs.clear()
        q = m.pose.pose.orientation
        base[i] = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))
    os.makedirs(a.out, exist_ok=True)
    np.savez(os.path.join(a.out, a.run + '.npz'), scan_th=d['scan_th'][:n], laser=laser, base=base, cb_s=cb_s)
    st = dict(run=a.run, seed=a.seed, skip_masked=a.skip_masked, map_yaml=a.map_yaml, align=a.align,
              scans=n, iters=pf.iters, build_s=t_build,
              cb_ms_mean=float(cb_s.mean() * 1e3), cb_ms_p50=float(np.median(cb_s) * 1e3),
              cb_ms_p99=float(np.percentile(cb_s, 99) * 1e3), cb_ms_max=float(cb_s.max() * 1e3),
              params={k: p[k] for k in sorted(p) if not isinstance(p[k], (dict, list))},
              downsampled_beams=int(len(pf.downsampled_angles)), numpy=np.__version__, python=sys.version.split()[0])
    with open(os.path.join(a.out, a.run + '.json'), 'w') as f:
        json.dump(st, f, indent=1)
    print(json.dumps({k: st[k] for k in ('run', 'seed', 'scans', 'iters', 'cb_ms_mean', 'cb_ms_p99')}))


if __name__ == '__main__':
    main()
