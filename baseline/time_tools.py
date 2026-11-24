#!/usr/bin/env python3
"""Per-call timing of the ORIGINAL Python on the inputs of crates/unicorn-tools/examples/timing.rs.

ROS stubs replace rclpy, so these numbers leave out rclpy's own costs (clock calls, publishing), on
both sides. Run: taskset -c <core> baseline/.env/bin/python baseline/time_tools.py
"""
import sys

sys.dont_write_bytecode = True  # the original trees are the comparison baseline; leave them untouched

import copy
import importlib.util
import json
import math
import os
import sys
import time
import types
import warnings

warnings.filterwarnings("ignore")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_tools_fixtures as g
import numpy as np
from gen_tools_fixtures import Clock, FakeTime, Node, Odometry, URS, MAP_DIR, WpntArray, wpnts_of, Joy, LaserScan, AckermannDriveStamped, load, params_flat


class Null:
    def publish(self, m):
        pass

    def get_subscription_count(self):
        return 0


def report(name, n, f):
    t = time.perf_counter()
    for _ in range(n):
        f()
    print(f"{name} {(time.perf_counter() - t) / n * 1e9:.1f}", flush=True)


def main():
    iqp = wpnts_of("global_traj_wpnts_iqp")
    sp = wpnts_of("global_traj_wpnts_sp")

    mux = load(os.path.join(URS, "stack_master/scripts/simple_mux_node.py"), "mux_t")
    T = 1000 * 10 ** 9
    def make(estop):
        Clock.now_ns = T
        Node.overrides = dict(use_estop=estop)
        n = mux.SimpleMuxNode()
        n.drive_pub = Null()
        n.subs["/joy"](Joy([], [0, 0, 0, 0, 0, 1]))
        m = AckermannDriveStamped()
        m.header.stamp = FakeTime(T).to_msg()
        m.header.frame_id = "auto"
        m.drive.speed = 2.5
        n.subs["high_level/ackermann_cmd"](m)
        return n
    n = make(False)
    report("mux_tick", 100000, n._loop)
    n = make(True)
    o = Odometry()
    o.twist.twist.linear.x = 3.0
    n.subs["/vesc/odom"](o)
    n.subs["/scan"](LaserScan(-2.35, 4.7 / 1079.0, [10.0] * 1080))
    n._logger = g.Logger()
    report("mux_tick_estop_1080", 5000, n._loop)

    st = load(os.path.join(URS, "race_utils/f110_utils/nodes/sector_tuner/sector_tuner/sector_tuner.py"), "st_t")
    d = dict(save_params=False, global_limit=1.2, n_sectors=3)
    for i, (a, b, s) in enumerate([(0, 200, 0.5), (201, 500, 0.9), (501, 778, 1.3)]):
        d[f"Sector{i}"] = dict(start=a, end=b, scaling=s, only_FTG=False, no_FTG=False)
    Node.overrides = params_flat(d)
    n = st.SectorTuner()
    n.scaled_points_pub = Null()
    n.global_waypoints_cb(WpntArray(copy.deepcopy(iqp)))
    n.timer_callback()
    n.global_waypoints_cb(WpntArray(copy.deepcopy(iqp)))
    report("sector_tick_778", 100, n.timer_callback)

    ot = load(os.path.join(URS, "race_utils/f110_utils/nodes/overtaking_sector_tuner/overtaking_sector_tuner/ot_interpolator.py"), "ot_t")
    d = dict(save_params=False, n_sectors=2, yeet_factor=1.25, spline_len=30, ot_sector_begin=0.5)
    d["Overtaking_sector0"] = dict(start=0, end=366, ot_flag=True)
    d["Overtaking_sector1"] = dict(start=367, end=777, ot_flag=True)
    Node.overrides = params_flat(d)
    n = ot.OvertakingInterpolator()
    n.glb_wpnts_og_cb(WpntArray(copy.deepcopy(iqp)))
    n.glb_wpnts_cb(WpntArray(copy.deepcopy(iqp)))
    n.glb_wpnts_sp_cb(WpntArray(copy.deepcopy(sp)))
    n.converter = n.initialize_converter()
    sched = n.get_interpolating_schedule()
    def reint():
        n.interpolate_line(sched)
        n.recalculate_ot_s()
    report("ot_reinterpolate", 3, reint)

    rep = load(os.path.join(URS, "race_utils/f110_utils/nodes/frenet_odom_republisher/frenet_odom_republisher/frenet_odom_republisher_node.py"), "fr_t")
    Node.overrides = {}
    n = rep.FrenetOdomRepublisher()
    n.frenet_odom_publisher_ = Null()
    n.frenet_pose_publisher_ = Null()
    n.global_trajectory_callback(WpntArray(iqp))
    w = iqp[300]
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = w.x_m + 0.1, w.y_m - 0.1
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(0.3), math.cos(0.3)
    m.twist.twist.linear.x, m.twist.twist.linear.y = 3.0, 0.1
    report("frenet_odom", 3000, lambda: n.odom_callback(m))

    lap = load(os.path.join(URS, "race_utils/f110_utils/nodes/lap_analyser/lap_analyser/lap_analyser.py"), "lap_t")
    lap.open = lambda p, m="r": __import__("io").StringIO()
    lap.os = types.SimpleNamespace(path=types.SimpleNamespace(realpath=lambda p: p, join=os.path.join, dirname=os.path.dirname, exists=lambda p: True), makedirs=lambda p: None)
    Node.overrides = {}
    n = lap.LapAnalyser()
    n.waypoints_cb(WpntArray(iqp))
    xy = Odometry()
    xy.pose.pose.position.x, xy.pose.pose.position.y = 1.0, 2.0
    n.odom_xy_cb(xy)
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = 30.0, 0.1
    report("lap_frenet_odom", 20000, lambda: n.frenet_odom_cb(m))

    el = load(os.path.join(URS, "sensor/elrs_joy/elrs_joy/elrs_joy_node.py"), "el_t")
    Clock.now_ns = 1000 * 10 ** 9
    Node.overrides = {}
    n = el.ELRSJoyNode()
    n.joy_pub, n.debug_ch_pub, n.debug_stats_pub = Null(), Null(), Null()
    payload = bytearray(22)
    bits = 0
    for ch in [1200, 900, 1100, 1100, 992, 992, 1500, 992, 992, 992, 992, 992, 992, 992, 992, 992]:
        for b in range(11):
            if ch >> b & 1:
                payload[bits // 8] |= 1 << (bits % 8)
            bits += 1
    body = bytes([0x16]) + bytes(payload)
    frame = bytes([0xC8, 24]) + body + bytes([el.ELRSJoyNode.crsf_crc8(body)])

    class Port:
        in_waiting = len(frame)
        is_open = True

        def read(self, k):
            return frame

    n.serial_port = Port()
    Clock.now_ns = 1000 * 10 ** 9 + 300_000_000
    n.spin_once()
    n._logger = g.Logger()
    def spin():
        Clock.now_ns += 100_000
        n.spin_once()
    report("elrs_spin_one_frame", 20000, spin)

    from odom_calib import calibrate, evaluate, fusion, gt, report as rp
    d = g.synth_bag()
    OLD = dict(speed_gain=4614.0, speed_offset=0.0, servo_gain=-1.2135, servo_offset=0.5304)
    def pipeline():
        gtm = gt.compute_gt_motion(d.gt)
        sc = calibrate.calibrate_speed(d, gtm, old_gain=OLD["speed_gain"], old_offset=OLD["speed_offset"])
        dist = calibrate.distance_check(d, gtm, OLD["speed_gain"], sc.gain)
        stc = calibrate.calibrate_steering(d, gtm, wheelbase=0.33, old_gain=OLD["servo_gain"], old_offset=OLD["servo_offset"])
        tr = fusion.build_estimators(d, gtm, sc, stc, wheelbase=0.33, old_gain=OLD["speed_gain"], old_servo_gain=OLD["servo_gain"], old_servo_off=OLD["servo_offset"])
        ms = [evaluate.evaluate(t, gtm, align="anchor")[0] for t in tr]
        m_vo, _ = evaluate.evaluate(fusion.Traj("vesc_odom_rec", d.vo.t, d.vo.x, d.vo.y, d.vo.yaw), gtm, align="umeyama")
        m_vo.name = "vesc_odom_rec*"
        ms.append(m_vo)
        rp.build_report("bag.mcap", d.duration, sc, stc, dist, ms, OLD, 0.33)
    report("odom_calib_pipeline", 3, pipeline)

    on = load(os.path.join(URS, "race_utils/odom_calib/odom_calib/online_tuner_node.py"), "on_t")
    on.pitwall = types.SimpleNamespace(init=lambda n: None, log=lambda k, v: None, event=lambda s: None)
    with open(os.path.join(g.OUT, "tools_online.json")) as f:
        events = json.load(f)["cases"]["normal"]["events"]
    spent, ticks = 0.0, 0
    for _ in range(5):
        Node.overrides = {}
        n = on.OnlineVescTuner()
        n._logger = g.Logger()
        for e in events:
            Clock.now_ns = int(round(e[1] * 1e9))
            if e[0] == "odom":
                m = Odometry()
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = e[2], e[3], e[4]
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(e[5] / 2), math.cos(e[5] / 2)
                n._odom_cb(m)
            elif e[0] == "core":
                n._core_cb(types.SimpleNamespace(state=types.SimpleNamespace(speed=e[2])))
            elif e[0] == "servo":
                n._servo_cb(g.Scalar(e[2]))
            else:
                t0 = time.perf_counter()
                n._on_tick()
                spent += time.perf_counter() - t0
                ticks += 1
    print(f"online_tick {spent / ticks * 1e9:.1f}", flush=True)

    fm = load(os.path.join(URS, "stack_master/scripts/finish_map.py"), "fm_t")
    import tempfile
    tmp = tempfile.mkdtemp()
    report("pgm_to_png_f", 5, lambda: fm.FinishMapNode._pgm_to_png(os.path.join(MAP_DIR, "f.pgm"), os.path.join(tmp, "a.png")))
    import shutil
    shutil.rmtree(tmp)


if __name__ == "__main__":
    main()
