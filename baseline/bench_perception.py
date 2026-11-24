#!/usr/bin/env python3
"""Per-tick timing of the original multi_tracking.py and the original detect.cpp, on the same
inputs as crates/unicorn-perception/examples/bench_perception.rs. Run gen_perception_fixtures.py
first. Prints one JSON object.

    bench_perception.py tracker <repeats>         Python tracker: predict + update + publish
    bench_perception.py tracker_markers <repeats> as above plus publish_Marker
    bench_perception.py detect_case <path> <gray> writes the harness's case file for all scenarios
"""
import json
import os
import sys
import time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_perception_fixtures as g


def detect_case(path, gray_path):
    with open(os.path.join(g.BUILD, "perception_scans.json")) as f:
        meta = json.load(f)
    detect_params, _ = g.yaml_blocks()
    text, gray = g.f_map()
    share, gp = g.map_setup(os.path.dirname(path), "f", text, gray)
    os.replace(gp, gray_path)
    ticks = []
    for s in meta["scenarios"]:
        ticks += g.scenario_ticks(meta, s)
    g.write_case(path, share, "f", detect_params, g.raceline(), os.path.join(g.BUILD, "perception_scans.bin"), ticks)


def tracker(repeats, markers):
    import numpy as np
    g.install_stubs()
    mt = g.load_tracking_module()
    _, params = g.yaml_blocks()
    wpnts = g.raceline()
    with open(os.path.join(g.BUILD, "perception_scans.json")) as f:
        meta = json.load(f)
    with open(os.path.join(g.FIX, "perception_detect_golden.json")) as f:
        detect = json.load(f)
    scans = np.fromfile(os.path.join(g.BUILD, "perception_scans.bin"), dtype=np.float32)
    n = meta["num_beams"]
    times = []
    for _ in range(repeats):
        for s in meta["scenarios"]:
            det = detect["scenarios"][s["name"]]["ticks"]
            node = g.make_node(mt, params, wpnts)
            for k in range(len(det)):
                arr = g.types.SimpleNamespace(
                    obstacles=[g.Obstacle(s_center=o[5], d_center=o[6], size=o[7]) for o in det[k]["obstacles"]],
                    header=g.types.SimpleNamespace(stamp=k))
                node.obstacleCallback(arr)
                c = s["car"][k]
                node.carStateCallback(g.odom_frenet(c[0]))
                node.carStateGlobCallback(g.odom_glob(c[1], c[2], c[3]))
                node.scansCallback(g.types.SimpleNamespace(
                    ranges=scans[s["offset"] + k * n: s["offset"] + (k + 1) * n].astype(float).tolist()))
                t0 = time.perf_counter_ns()
                node.opponents_predict()
                node.update()
                node.publishObstacles()
                if markers:
                    node.publish_Marker()
                times.append(time.perf_counter_ns() - t0)
    times.sort()
    pct = lambda q: times[int(q * (len(times) - 1))]
    print(json.dumps({"ticks": len(times), "mean_ns": round(sum(times) / len(times)), "p50_ns": pct(0.5),
                      "p99_ns": pct(0.99), "max_ns": pct(1.0)}))


if __name__ == "__main__":
    mode = sys.argv[1]
    if mode == "detect_case":
        detect_case(sys.argv[2], sys.argv[3])
    else:
        tracker(int(sys.argv[2]), mode == "tracker_markers")
