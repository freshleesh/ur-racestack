"""cache /locest/odometry (what the car's locest published) of a bag -> cache/<bag>_locodom.npy [t, x, y, yaw]"""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from locest.data import CACHE, BAGS

def load(bag):
    f = os.path.join(CACHE, bag + '_locodom.npy')
    if os.path.exists(f):
        return np.load(f)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(BAGS, bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/locest/odometry']))
    out = []
    while r.has_next():
        _, d, _ = r.read_next()
        m = deserialize_message(d, Odometry)
        q = m.pose.pose.orientation
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    A = np.array(out); np.save(f, A); return A

if __name__ == '__main__':
    A = load(sys.argv[1]); print(A.shape, A[0], A[-1])
