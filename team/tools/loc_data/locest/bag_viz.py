#!/usr/bin/env python3
"""Copy a bag and add what RViz needs to replay it: TF map -> base_link and the 2D map.

    python3 -m locest.bag_viz <in_bag_dir> <out_bag_dir> --map <map.yaml>
        [--pose live|kiss|npy:<poses.npy>|gt:<gt.npz>] [--grid-topic /locest/grid]

Every message of the input bag is copied unchanged. Added:
  /tf            tf2_msgs/TFMessage, map -> base_link, one per pose sample, written at the pose's time
  <grid topic>   nav_msgs/OccupancyGrid from the map yaml/pgm, offered as transient local, at the bag start and
                 again every 2 s, so it shows up even when playback starts in the middle (--start-offset, seeking)
  --cells F      (optional) the locest cell map as a second grid on /locest/cells, same timing as the grid
  /tf_static     the bag's own static transforms are repeated every 1 s for the same reason
  /loc_offline/odometry  (only for --pose npy / gt) the reconstructed pose as nav_msgs/Odometry, so it is never
                 confused with what the car itself published
Pose sources:
  live   /locest/odometry recorded in the bag (what the car drove on)
  kiss   /kiss_loc/odometry recorded in the bag (KISS-ICP live output)
  npy:F  offline locest poses [t, x, y, z, yaw, ...] (loc_data eval/runs/.../<bag>_poses.npy)
  gt:F   GLIM ground truth npz (t, x, y, yaw, valid)
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
import yaml
from PIL import Image
from rclpy.serialization import deserialize_message, serialize_message
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage
from builtin_interfaces.msg import Time

def _qos(latched):
    from rosbag2_py._storage import QoS
    q = QoS(1 if latched else 100).reliable()
    return [q.transient_local() if latched else q.durability_volatile()]


def stamp(t):
    return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)) % 1000000000)


def grid_msg(map_yaml, t):
    m = yaml.safe_load(open(map_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(map_yaml), m['image'])).convert('L'), float)
    p = (255.0 - img) / 255.0 if not m.get('negate', 0) else img / 255.0
    occ = np.full(p.shape, -1, np.int8)
    occ[p > m.get('occupied_thresh', 0.65)] = 100
    occ[p < m.get('free_thresh', 0.196)] = 0
    occ = np.flipud(occ)                       # image row 0 = top; grid row 0 = origin
    g = OccupancyGrid()
    g.header.frame_id = 'map'
    g.header.stamp = stamp(t)
    g.info.map_load_time = stamp(t)
    g.info.resolution = float(m['resolution'])
    g.info.width, g.info.height = int(occ.shape[1]), int(occ.shape[0])
    g.info.origin.position.x, g.info.origin.position.y = float(m['origin'][0]), float(m['origin'][1])
    g.info.origin.orientation.w = 1.0
    g.data = occ.ravel().tolist()
    return g


def cells_grid_msg(npz, t):
    """OccupancyGrid of a locest cell map (cell centers, GLIM frame): what locest actually matches against"""
    Z = np.load(npz); C = Z['cells']; res = float(Z['res'])
    o = np.floor(C.min(0) / res) * res - 0.5
    ij = np.floor((C - o) / res).astype(int)
    W, H = ij[:, 0].max() + 21, ij[:, 1].max() + 21
    occ = np.zeros((H, W), np.int8); occ[ij[:, 1], ij[:, 0]] = 100
    g = OccupancyGrid()
    g.header.frame_id = 'map'; g.header.stamp = stamp(t); g.info.map_load_time = stamp(t)
    g.info.resolution = res; g.info.width, g.info.height = int(W), int(H)
    g.info.origin.position.x, g.info.origin.position.y = float(o[0]), float(o[1]); g.info.origin.orientation.w = 1.0
    g.data = occ.ravel().tolist()
    return g


def tf_msg(t, x, y, yaw, child='base_link'):
    ts = TransformStamped()
    ts.header.stamp = stamp(t)
    ts.header.frame_id = 'map'
    ts.child_frame_id = child
    ts.transform.translation.x, ts.transform.translation.y = float(x), float(y)
    ts.transform.rotation.z, ts.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return TFMessage(transforms=[ts])


def odom_msg(t, x, y, yaw):
    o = Odometry()
    o.header.stamp = stamp(t)
    o.header.frame_id = 'map'
    o.child_frame_id = 'base_link'
    o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
    o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('inp'); ap.add_argument('out')
    ap.add_argument('--map', required=True)
    ap.add_argument('--pose', default='')
    ap.add_argument('--grid-topic', default='/locest/grid')
    ap.add_argument('--cells', default='', help='locest cell map npz, published as an extra grid (--cells-topic)')
    ap.add_argument('--cells-topic', default='/locest/cells')
    a = ap.parse_args()

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.inp, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = r.get_all_topics_and_types()
    names = {t.name for t in topics}
    if '/tf' in names and a.pose:
        raise SystemExit(f'{a.inp} already has /tf')

    # offline / gt pose list (written interleaved by time)
    extra = []
    if a.pose.startswith('npy:'):
        P = np.load(a.pose[4:])
        P = P[::max(1, int(round(0.01 / max(np.median(np.diff(P[:, 0])), 1e-4))))]   # ~100 Hz
        extra = [(float(p[0]), float(p[1]), float(p[2]), float(p[4])) for p in P]
    elif a.pose.startswith('gt:'):
        g = np.load(a.pose[3:]); v = g['valid']
        extra = [(float(t), float(x), float(y), float(w)) for t, x, y, w in zip(g['t'][v], g['x'][v], g['y'][v], g['yaw'][v])]
    live_topic = {'live': '/locest/odometry', 'kiss': '/kiss_loc/odometry'}.get(a.pose)

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=a.out, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for t in topics:
        w.create_topic(t)
    mk = lambda name, typ, latched: w.create_topic(rosbag2_py.TopicMetadata(  # noqa: E731
        0, name, typ, 'cdr', _qos(latched)))
    mk(a.grid_topic, 'nav_msgs/msg/OccupancyGrid', True)
    if a.cells:
        mk(a.cells_topic, 'nav_msgs/msg/OccupancyGrid', True)
    cgrid = None
    if a.pose:
        mk('/tf', 'tf2_msgs/msg/TFMessage', False)
    if extra:
        mk('/loc_offline/odometry', 'nav_msgs/msg/Odometry', False)

    grid = None
    t_grid = t_static = -1e18
    statics = []          # (data) of the bag's /tf_static messages, repeated every 1 s
    k = 0
    n_tf = 0
    while r.has_next():
        tp, data, tr = r.read_next()
        if grid is None:
            grid = serialize_message(grid_msg(a.map, tr * 1e-9))
            if a.cells:
                cgrid = serialize_message(cells_grid_msg(a.cells, tr * 1e-9))
        if tr - t_grid >= 2e9:
            w.write(a.grid_topic, grid, tr); t_grid = tr
            if cgrid is not None:
                w.write(a.cells_topic, cgrid, tr)
        if tp == '/tf_static':
            statics.append(data)
        elif statics and tr - t_static >= 1e9:
            for d in statics:
                w.write('/tf_static', d, tr)
            t_static = tr
        while k < len(extra) and int(extra[k][0] * 1e9) <= tr:
            t, x, y, yaw = extra[k]
            ns = int(t * 1e9)
            w.write('/tf', serialize_message(tf_msg(t, x, y, yaw)), ns)
            w.write('/loc_offline/odometry', serialize_message(odom_msg(t, x, y, yaw)), ns)
            k += 1; n_tf += 1
        w.write(tp, data, tr)
        if live_topic and tp == live_topic:
            o = deserialize_message(data, Odometry); q = o.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            ts = o.header.stamp.sec + o.header.stamp.nanosec * 1e-9
            w.write('/tf', serialize_message(tf_msg(ts, o.pose.pose.position.x, o.pose.pose.position.y, yaw)), tr)
            n_tf += 1
    del w
    print(f'{os.path.basename(a.out)}: grid + {n_tf} TF map->base_link ({a.pose or "no pose"})')


if __name__ == '__main__':
    main()
