"""Steering plant data of an ff run: servo command -> yaw rate, on a uniform 100 Hz grid.
    load(bag) -> dict(t, r, v, servo, delta)   (cached as <cache>/<bag>_plant2.npz)
  r     : yaw rate about base_link z [rad/s] (MicroStrain data_raw rotated by the bag's TF, gyro bias removed)
  v     : wheel speed [m/s] (/vesc/odom)
  servo : /vesc/commands/servo/position actually sent (zero-order hold, receive time)
  delta : servo converted back to a wheel angle with the car's calibration (servo_offset(bag), gain -1.0)
Bags: ~/bags/2026_11 (LOCEST_BAGS); IMU / wheel arrays come from loc_data/locest/data.py (LOCEST_CACHE).
"""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'loc_data'))
os.environ.setdefault('LOCEST_BAGS', os.path.expanduser('~/bags/2026_11'))
from locest.data import load as load_sensors, CACHE, BAGS  # noqa: E402

SERVO_OFFSET, SERVO_GAIN = 0.285, -1.0   # bags up to 2026-11-28


def servo_offset(bag):
    # servo horn re-seated 2026-11-30 ~15:00: centre 0.463 (range 0.06..0.89), gain still -1.0 (not re-measured)
    # bag_<unix time> (ur-pit recorder) and ff runs from 12-07 are all after the re-seat
    if bag.startswith('rec_'):
        return 0.463 if bag >= 'rec_1130_1500' else SERVO_OFFSET
    return 0.463


def _servo(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Float64
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(BAGS, bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/vesc/commands/servo/position']))
    out = []
    while r.has_next():
        _, d, t = r.read_next(); out.append((t * 1e-9, deserialize_message(d, Float64).data))
    return np.array(out)


def load(bag):
    f = os.path.join(CACHE, bag + '_plant2.npz')
    if os.path.exists(f):
        return dict(np.load(f))
    D = load_sensors(bag)
    imu, odom = D['imu'], D['odom']
    S = _servo(bag)
    # uniform 100 Hz grid: the IMU stamps alternate 6 / 12 ms (mean 10 ms), so 'median dt' is wrong (fixed 2026-11-30)
    ti = imu[:, 0]; o = np.argsort(ti, kind='stable'); ti = ti[o]; wi = imu[o, 1]
    t = np.arange(ti[0], ti[-1], 0.01)
    v = np.interp(t, odom[:, 0], odom[:, 1])
    ri = np.interp(t, ti, wi)
    still = np.abs(v) < 0.02
    r = ri - (np.median(ri[still]) if still.sum() > 100 else 0.0)
    j = np.clip(np.searchsorted(S[:, 0], t, side='right') - 1, 0, len(S) - 1)
    off = servo_offset(bag)
    servo = np.where(t >= S[0, 0], S[j, 1], off)
    delta = (servo - off) / SERVO_GAIN
    m = (t >= S[0, 0] - 0.5) & (t <= S[-1, 0] + 0.5)
    out = dict(t=t[m], r=r[m], v=v[m], servo=servo[m], delta=delta[m])
    np.savez(f, **out)
    return out


if __name__ == '__main__':
    for b in sys.argv[1:]:
        P = load(b); mv = P['v'] > 1
        print(f"{b}: {len(P['t'])} samples {P['t'][-1] - P['t'][0]:.0f} s, driving {mv.mean() * 100:.0f} %, "
              f"servo {P['servo'].min():.3f}..{P['servo'].max():.3f}, |r| max {np.abs(P['r']).max():.2f}, v max {P['v'].max():.2f}")
