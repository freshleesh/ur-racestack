#!/usr/bin/env python3
"""Runs the ORIGINAL particle filter (real range_libc, stubbed ROS) over a dataset written by
`pf_eval gen`, through its real callbacks. Output format matches `pf_eval run`.

    eval_pf_localization.py --data d.bin --seed S --particles N --out est.json [--frames K] [--init global]
"""
import argparse
import array
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ros_stubs
from ros_stubs import URS, Msg

ros_stubs.install()
import numpy as np
import yaml

sys.path.insert(0, os.path.join(URS, "state_estimation/particle_filter"))
from particle_filter import particle_filter as pfm  # noqa: E402

MAP_YAML = os.path.join(URS, "stack_master/maps/f/f.yaml")
LASER = 0.27
FOV = 4.7


def load(path):
    with open(path, "rb") as f:
        beams = int(np.frombuffer(f.read(4), "<u4")[0])
        dt = np.dtype([("h", "<f8", 8), ("r", "<f4", beams)])
        return np.frombuffer(f.read(), dt)


def make_filter(n, seed):
    p = yaml.safe_load(open(os.path.join(URS, "stack_master/config/pf.yaml")))["particle_filter"]["ros__parameters"]
    p = dict(p)
    p["max_particles"] = n
    ros_stubs.PARAMS = p
    ros_stubs.MAP_MESSAGE = ros_stubs.load_map_message(MAP_YAML)
    ros_stubs.TfBuffer.transform = (LASER, 0.0, 0.0)
    np.random.seed(seed)
    return pfm.ParticleFiler()


def set_pose(pf, x, y, yaw):
    pf.initialize_particles_pose(Msg(position=Msg(x=x, y=y), orientation=Msg(x=0.0, y=0.0, z=np.sin(yaw / 2), w=np.cos(yaw / 2))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--particles", type=int, default=2000)
    ap.add_argument("--frames", type=int, default=None)
    ap.add_argument("--init", default="pose")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    data = load(a.data)
    pf = make_filter(a.particles, a.seed)
    if a.init == "pose":
        h = data[0]["h"]
        set_pose(pf, h[1] + LASER * np.cos(h[3]), h[2] + LASER * np.sin(h[3]), h[3])
    est, times = [], []
    limit = len(data) if a.frames is None else min(a.frames, len(data))
    pub = pf.pubs["/pf/pose/odom"]
    for fr in data[:limit]:
        h = fr["h"]
        pf.odomCB(Msg(twist=Msg(twist=Msg(linear=Msg(x=float(h[6])), angular=Msg(z=float(h[7]))))))
        stamp = ros_stubs.Stamp(float(h[0]))
        # rclpy hands ranges over as array.array('f').
        msg = Msg(angle_min=-FOV / 2, angle_max=FOV / 2, ranges=array.array("f", fr["r"].tobytes()), header=Msg(stamp=stamp))
        t0 = time.perf_counter()
        pf.lidarCB(msg)
        times.append(time.perf_counter() - t0)
        m = pub.msgs[-1]
        pub.msgs.clear()
        est.append([m.pose.pose.position.x, m.pose.pose.position.y, 2 * np.arctan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)])
    json.dump({"impl": "python", "seed": a.seed, "particles": a.particles, "threads": 1, "init": a.init,
               "est": est, "update_s": times}, open(a.out, "w"))


if __name__ == "__main__":
    main()
