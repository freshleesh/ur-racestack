#!/usr/bin/env python3
"""Times the original GymBridge tick and ScanOverlay callback; see bridge_bench.rs."""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
T0 = time.perf_counter()
import gen_unicorn_virtual_fixtures as g
import numpy as np
import ros_stubs
from ros_stubs import Msg
t_imp = time.perf_counter() - T0

w = g.WP[75]
ros_stubs.PARAMS = g.bridge_params(sx=w["x_m"], sy=w["y_m"], stheta=w["psi_rad"], num_agent=2, sx1=w["x_m"] + 1.0, sy1=w["y_m"] + 1.5,
                                   stheta1=w["psi_rad"], raycaster_scan_noise_std=0.01)
t0 = time.perf_counter()
g.RaceCar.scan_simulator = None
node = g.gb.GymBridge()
print(f"imports {t_imp * 1e3:.0f} ms, startup {(time.perf_counter() - t0) * 1e3:.1f} ms")
node.drive_callback(g.drive_msg(0.5, 0.0))
node.opp_drive_callback(g.drive_msg(0.3, 0.0))
times = []
for k in range(2000):
    t0 = time.perf_counter()
    node.drive_timer_callback()
    times.append((time.perf_counter() - t0) * 1e6)
    for p in node.pubs.values():
        p.msgs.clear()
times = np.array(times)
print(f"bridge step: mean {times.mean():.1f} us, p50 {np.percentile(times, 50):.1f} us, p99 {np.percentile(times, 99):.1f} us")

ros_stubs.PARAMS = {}
o = g.so.ScanOverlay()
o._obs_cb("/sim/dynamic_obstacles", g.ObstacleArray(obstacles=[g.obstacle(x_m=2.0, y_m=0.5, size=0.2)]))
o._obs_cb("/sim/static_obstacles", g.ObstacleArray(obstacles=[g.obstacle(x_m=3.0, y_m=-1.0, size=0.3)]))
ros_stubs.TfBuffer.transform = (0.0, 0.0, 0.1)
msg = Msg(angle_min=-2.35, angle_max=2.35, angle_increment=4.7 / 2159, range_max=30.0, ranges=[5.0] * 2160, header=Msg(stamp=ros_stubs.Stamp(0.0), frame_id="laser"),
          time_increment=0.0, scan_time=0.0, range_min=0.0, intensities=[])
times = []
for _ in range(2000):
    t0 = time.perf_counter()
    o._scan_cb(msg)
    times.append((time.perf_counter() - t0) * 1e6)
    o.pub.msgs.clear()
times = np.array(times)
print(f"overlay: mean {times.mean():.1f} us, p50 {np.percentile(times, 50):.1f} us, p99 {np.percentile(times, 99):.1f} us")
