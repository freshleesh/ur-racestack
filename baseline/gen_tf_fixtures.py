#!/usr/bin/env python3
"""Golden fixtures for crates/unicorn-perception/src/tf_tree.rs from the real tf2 buffer.
Needs ROS, so run it in docker:  docker/run.sh python3 baseline/gen_tf_fixtures.py
"""
import json
import math
import os
import random

import rclpy.time
import tf2_ros
from geometry_msgs.msg import TransformStamped

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "perception_tf_golden.json")


def quat(yaw, pitch=0.0):
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return [-sy * sp, cy * sp, sy * cp, cy * cp]


def run(ops, queries_after_each=True):
    """ops: [parent, child, stamp_ns, [x, y, z], [qx, qy, qz, qw], is_static]"""
    buf = tf2_ros.Buffer()
    steps = []
    for op in ops:
        parent, child, stamp, t, q, is_static = op
        m = TransformStamped()
        m.header.frame_id = parent
        m.child_frame_id = child
        m.header.stamp.sec = stamp // 1_000_000_000
        m.header.stamp.nanosec = stamp % 1_000_000_000
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t
        r = m.transform.rotation
        r.x, r.y, r.z, r.w = q
        try:
            (buf.set_transform_static if is_static else buf.set_transform)(m, "gen")
        except Exception as e:  # tf2 reports rejections through its return value or an error
            print("set failed", e)
        results = {}
        for tgt, src in QUERIES:
            try:
                v = buf.lookup_transform(tgt, src, rclpy.time.Time())
                tr, ro = v.transform.translation, v.transform.rotation
                results[f"{tgt}|{src}"] = [tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w]
            except Exception as e:
                results[f"{tgt}|{src}"] = None
        steps.append(results)
    return {"ops": ops, "steps": steps}


QUERIES = [("map", "laser"), ("laser", "map"), ("odom", "laser"), ("base_link", "odom"), ("laser", "laser"),
           ("map", "nowhere"), ("map", "island"), ("laser", "other_child")]


def stack_like():
    """map -> odom (slow), odom -> base_link (fast), base_link -> laser (static): the car's tree."""
    rng = random.Random(5)
    ops = [["base_link", "laser", 0, [0.27, 0.0, 0.11], quat(0.0), True]]
    for k in range(120):
        t = 1_000_000_000 + k * 10_000_000
        yaw = 0.02 * k + rng.uniform(-1e-3, 1e-3)
        if k % 4 == 0:
            ops.append(["odom", "base_link", t, [0.05 * k, 0.01 * k, 0.0], quat(yaw), False])
        if k % 10 == 3:
            ops.append(["map", "odom", t, [1.0 + 0.001 * k, -2.0, 0.0], quat(0.3 + 0.001 * k), False])
    return ops


def edge_cases():
    q0 = quat(0.0)
    return [
        ["base_link", "laser", 0, [0.27, 0.0, 0.0], q0, False],  # dynamic with stamp 0
        ["odom", "base_link", 5_000_000_000, [1.0, 0.0, 0.0], quat(1.0), False],
        ["odom", "base_link", 5_000_000_000, [9.0, 0.0, 0.0], quat(2.0), False],  # repeated stamp
        ["odom", "base_link", 4_000_000_000, [0.5, 0.0, 0.0], quat(0.5), False],  # older sample
        ["map", "odom", 4_500_000_000, [0.0, 3.0, 0.0], quat(-3.0), False],
        ["map", "odom", 4_700_000_000, [0.0, 4.0, 0.0], quat(3.0), False],  # slerp across +-pi
        ["odom", "base_link", 16_000_000_000, [2.0, 0.0, 0.0], quat(0.1), False],  # prunes older
        ["other_root", "island", 6_000_000_000, [1.0, 1.0, 1.0], q0, False],
        ["base_link", "other_child", 16_000_000_000, [0.0, 1.0, 0.0], quat(0.2, 0.3), False],
        ["/odom", "/base_link", 17_000_000_000, [2.5, 0.0, 0.0], quat(0.2), False],  # leading slash
        ["base_link", "laser", 1_000_000_000, [0.3, 0.0, 0.0], q0, True],  # static after dynamic
        ["map", "odom", 17_000_000_000, [0.0, 5.0, 0.0], quat(0.7, 0.4), False],
    ]


def static_only():
    return [
        ["map", "odom", 0, [1.0, 2.0, 3.0], quat(0.5, 0.2), True],
        ["odom", "base_link", 123, [1.0, 0.0, 0.0], quat(-0.4), True],
        ["base_link", "laser", 0, [0.1, 0.2, 0.0], quat(1.1, -0.3), True],
        ["base_link", "laser", 999, [0.4, 0.2, 0.0], quat(1.3, -0.3), True],  # replaces
    ]


def kind_changes():
    q0 = quat(0.0)
    return [
        ["map", "laser", 5_000_000_000, [1.0, 0.0, 0.0], q0, False],
        ["map", "laser", 3_000_000_000, [2.0, 0.0, 0.0], q0, True],
        ["map", "laser", 6_000_000_000, [3.0, 0.0, 0.0], q0, False],
        ["map", "laser", 2_000_000_000, [4.0, 0.0, 0.0], q0, False],
        ["map", "laser", 7_000_000_000, [5.0, 0.0, 0.0], q0, True],
        ["map", "laser", 5_000_000_000, [6.0, 0.0, 0.0], q0, False],
        ["map", "laser", 6_000_000_000, [7.0, 0.0, 0.0], q0, False],
        ["laser", "other_child", 9_000_000_000, [1.0, 0.0, 0.0], q0, False],
    ]


def main():
    cases = {"stack_like": run(stack_like()), "edge_cases": run(edge_cases()), "static_only": run(static_only()),
             "kind_changes": run(kind_changes())}
    with open(OUT, "w") as f:
        json.dump(cases, f)
    for name, c in cases.items():
        ok = sum(v is not None for s in c["steps"] for v in s.values())
        total = sum(len(s) for s in c["steps"])
        print(name, "ops", len(c["ops"]), "lookups ok", ok, "of", total)


if __name__ == "__main__":
    main()
