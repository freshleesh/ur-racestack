"""Collect a stationary snapshot of GL-5 (/scan) and Mid-360 (/livox/lidar) for extrinsic calibration.

    source laptop/unicorn_laptop.sh && python3 calib/collect.py calib/snapshot.npz

The car must not move while this runs (~4 s).
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

N_SCANS = 80        # GL-5 @ 40 Hz -> 2 s
N_CLOUDS = 30       # Mid-360 @ 10 Hz -> 3 s (non-repetitive pattern fills in over time)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'calib/snapshot.npz'
    rclpy.init()
    node = Node('calib_collect')
    scans, clouds = [], []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/livox/lidar', clouds.append, qos_profile_sensor_data)
    t0 = time.time()
    while (len(scans) < N_SCANS or len(clouds) < N_CLOUDS) and time.time() - t0 < 20:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(scans) < 10 or len(clouds) < 5:
        sys.exit(f'not enough data: {len(scans)} scans, {len(clouds)} clouds')

    s0 = scans[0]
    R = np.array([list(s.ranges) for s in scans[:N_SCANS]], dtype=np.float64)
    R[~np.isfinite(R)] = np.nan
    ranges = np.nanmedian(R, axis=0)                         # per-beam median over time
    angles = s0.angle_min + np.arange(len(s0.ranges)) * s0.angle_increment

    pts = []
    for c in clouds[:N_CLOUDS]:
        a = pc2.read_points_numpy(c, field_names=('x', 'y', 'z'), skip_nans=True)
        pts.append(np.asarray(a, dtype=np.float64).reshape(-1, 3))
    cloud = np.vstack(pts)

    np.savez_compressed(out, ranges=ranges, angles=angles, cloud=cloud,
                        scan_frame=s0.header.frame_id, cloud_frame=clouds[0].header.frame_id)
    print(f'saved {out}: {len(scans)} scans -> {np.isfinite(ranges).sum()} beams, '
          f'{len(clouds)} clouds -> {len(cloud)} points')


if __name__ == '__main__':
    main()
