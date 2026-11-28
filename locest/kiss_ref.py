"""Live KISS output in a bag -> gt/<bag>_gt.npz (reference poses, base_link in the GLIM map frame) + recv delay.
    python3 -m locest.kiss_ref <bag_dir> [topic=/kiss_loc/odometry]"""
import math, os, sys
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def main(bagdir, topic='/kiss_loc/odometry'):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bagdir, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    rows = []
    while r.has_next():
        _, data, trecv = r.read_next()
        m = deserialize_message(data, Odometry); p = m.pose.pose; q = p.orientation
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), trecv * 1e-9,
                     m.twist.twist.linear.x))
    A = np.array(rows); A = A[np.argsort(A[:, 0])]
    _, u = np.unique(A[:, 0], return_index=True); A = A[u]
    bag = os.path.basename(os.path.normpath(bagdir)); n = len(A)
    np.savez(os.path.join(L, 'gt', bag + '_gt.npz'), t=A[:, 0], x=A[:, 1], y=A[:, 2], yaw=A[:, 3], recv=A[:, 4],
             fit=np.ones(n), conv=np.ones(n, bool), valid=np.ones(n, bool), source='kiss')
    print(f'{bag}: {n} KISS poses, {A[-1,0]-A[0,0]:.1f} s, path {np.sum(np.hypot(np.diff(A[:,1]), np.diff(A[:,2]))):.0f} m')

if __name__ == '__main__':
    main(*sys.argv[1:])
