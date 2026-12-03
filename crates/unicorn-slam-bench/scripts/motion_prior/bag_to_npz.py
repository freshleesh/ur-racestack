#!/usr/bin/env python3
"""ROS 2 bag -> one npz with what the motion prior needs (header stamps, IMU rotated into base_link).

    python3 bag_to_npz.py <bag folder> <out.npz> [--imu /microstrain/imu/data] [--ref /locest/odometry]

Arrays (times in s, header stamps):
  imu_t, gyro (N,3), acc (N,3)       IMU in base_link (rotation from /tf_static base_link -> IMU frame)
  odom_t, odom_vx                    /vesc/odom twist.linear.x (wheel speed as the driver computes it)
  core_t, erpm, i_motor, duty        /vesc/sensors/core (state.speed, current_motor, duty_cycle)
  cmd_t, cmd_steer, cmd_speed        --cmd (AckermannDriveStamped)
  ref_t, ref_xy (M,2), ref_yaw, ref_vx   --ref Odometry (a reference pose, e.g. another localizer), if present
  meta                               json string: topics, frames, the IMU rotation used
Needs `rosbags` (pip). Reads mcap or sqlite3.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def qmat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def static_rotation(edges, parent, child):
    """Rotation parent <- child through the static TF tree (breadth-first), None if not connected."""
    frontier = [(parent, np.eye(3))]
    seen = {parent}
    while frontier:
        f, R = frontier.pop(0)
        if f == child:
            return R
        for (p, c), Rpc in edges.items():
            if p == f and c not in seen:
                seen.add(c); frontier.append((c, R @ Rpc))
            elif c == f and p not in seen:
                seen.add(p); frontier.append((p, R @ Rpc.T))
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--imu', default='/microstrain/imu/data')
    ap.add_argument('--odom', default='/vesc/odom')
    ap.add_argument('--core', default='/vesc/sensors/core')
    ap.add_argument('--cmd', default='/vesc/ackermann_cmd')
    ap.add_argument('--ref', default='/locest/odometry')
    ap.add_argument('--base', default='base_link')
    a = ap.parse_args()
    ts = get_typestore(Stores.ROS2_JAZZY)
    imu, odom, core, cmd, ref = [], [], [], [], []
    edges, imu_frame = {}, None
    with AnyReader([Path(a.bag)], default_typestore=ts) as r:
        topics = {a.imu, a.odom, a.core, a.cmd, a.ref, '/tf_static'}
        cons = [c for c in r.connections if c.topic in topics]
        for c, _, raw in r.messages(connections=cons):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/tf_static':
                for t in m.transforms:
                    q = t.transform.rotation
                    edges[(t.header.frame_id, t.child_frame_id)] = qmat((q.x, q.y, q.z, q.w))
            elif c.topic == a.imu:
                imu_frame = m.header.frame_id
                imu.append((stamp(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
            elif c.topic == a.odom:
                odom.append((stamp(m.header), m.twist.twist.linear.x))
            elif c.topic == a.core:
                s = m.state
                core.append((stamp(m.header), s.speed, s.current_motor, s.duty_cycle))
            elif c.topic == a.cmd:
                cmd.append((stamp(m.header), m.drive.steering_angle, m.drive.speed))
            elif c.topic == a.ref:
                p = m.pose.pose
                yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                                 1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
                ref.append((stamp(m.header), p.position.x, p.position.y, yaw, m.twist.twist.linear.x))
    R = static_rotation(edges, a.base, imu_frame) if imu_frame else None
    if imu_frame and R is None:
        raise SystemExit(f'no static TF {a.base} -> {imu_frame}')
    out = {}
    if imu:
        I = np.array(sorted(imu))
        out.update(imu_t=I[:, 0], gyro=I[:, 1:4] @ R.T, acc=I[:, 4:7] @ R.T)
    if odom:
        O = np.array(sorted(odom)); out.update(odom_t=O[:, 0], odom_vx=O[:, 1])
    if core:
        C = np.array(sorted(core)); out.update(core_t=C[:, 0], erpm=C[:, 1], i_motor=C[:, 2], duty=C[:, 3])
    if cmd:
        D = np.array(sorted(cmd)); out.update(cmd_t=D[:, 0], cmd_steer=D[:, 1], cmd_speed=D[:, 2])
    if ref:
        F = np.array(sorted(ref)); out.update(ref_t=F[:, 0], ref_xy=F[:, 1:3], ref_yaw=F[:, 3], ref_vx=F[:, 4])
    out['meta'] = json.dumps({'bag': Path(a.bag).name, 'imu': a.imu, 'imu_frame': imu_frame, 'base': a.base,
                              'R_base_imu': None if R is None else np.round(R, 6).tolist(),
                              'counts': {k: int(len(v)) for k, v in
                                         dict(imu=imu, odom=odom, core=core, cmd=cmd, ref=ref).items()}})
    np.savez_compressed(a.out, **out)
    print(a.out, out['meta'])


if __name__ == '__main__':
    main()
