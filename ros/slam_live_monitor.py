#!/usr/bin/env python3
"""Live localization error: /car_state/odom (what the driver sees) vs /car_state/odom, matched by
stamp (nearest within 10 ms), and /slam/latency_ms. Writes a JSON summary when done."""
import bisect, json, math, sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Mon(Node):
    def __init__(self):
        super().__init__('ur_slam_live_monitor')
        self.truth_t, self.truth = [], []
        self.est = []
        self.lat = []
        self.raw = []
        self.create_subscription(Odometry, '/car_state/odom', self.on_truth, 100)
        self.create_subscription(Odometry, '/slam/odom', self.on_est, 100)
        self.create_subscription(Float32, '/slam/latency_ms', lambda m: self.lat.append(m.data), 100)

    @staticmethod
    def st(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def stream(self, kind, m):
        p = m.pose.pose; tw = m.twist.twist
        now = self.get_clock().now().nanoseconds * 1e-9
        c = m.pose.covariance
        self.raw.append('%s,%.4f,%.4f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%.6e,%.6e,%.6e,%.6e' % (kind, self.st(m), now, p.position.x, p.position.y, yaw(p.orientation), tw.linear.x, tw.linear.y, tw.angular.z, c[0], c[1], c[7], c[35]))

    def on_truth(self, m):
        self.stream('truth', m)
        p = m.pose.pose
        self.truth_t.append(self.st(m)); self.truth.append((p.position.x, p.position.y, yaw(p.orientation)))

    def on_est(self, m):
        self.stream('slam', m)
        p = m.pose.pose
        self.est.append((self.st(m), p.position.x, p.position.y, yaw(p.orientation)))


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))] if v else float('nan')


def main():
    out, dur = sys.argv[1], float(sys.argv[2])
    rclpy.init(); n = Mon(); end = time.time() + dur + 30; last = time.time()
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - last > 5:
            last = time.time(); summarize(n, out)
    summarize(n, out)


def summarize(n, out):
    err, yerr = [], []
    rows = []
    for t, x, y, th in n.est:
        i = bisect.bisect_left(n.truth_t, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(n.truth_t)), key=lambda j: abs(n.truth_t[j] - t), default=None)
        if best is None or abs(n.truth_t[best] - t) > 0.01:
            continue
        tx, ty, tth = n.truth[best]
        err.append(math.hypot(x - tx, y - ty)); yerr.append(abs(math.degrees((th - tth + math.pi) % (2 * math.pi) - math.pi)))
        rows.append('%.3f,%.3f,%.3f,%.4f,%.3f' % (t, tx, ty, err[-1], yerr[-1]))
    s = {'n_est': len(n.est), 'n_matched': len(err), 'pos_err_mean_m': sum(err) / max(1, len(err)), 'pos_err_p95_m': pct(err, 0.95),
         'pos_err_max_m': max(err, default=float('nan')), 'yaw_err_mean_deg': sum(yerr) / max(1, len(yerr)), 'yaw_err_p95_deg': pct(yerr, 0.95),
         'frac_err_gt_0_5m': sum(e > 0.5 for e in err) / max(1, len(err)),
         'latency_mean_ms': sum(n.lat) / max(1, len(n.lat)), 'latency_p99_ms': pct(n.lat, 0.99), 'latency_max_ms': max(n.lat, default=float('nan'))}
    with open(out.replace('.json', '_stream.csv'), 'w') as f:
        f.write('kind,stamp,recv,x,y,yaw,vx,vy,wz,cxx,cxy,cyy,cyaw\n' + '\n'.join(n.raw) + '\n')
    with open(out.replace('.json', '_err.csv'), 'w') as f:
        f.write('t,true_x,true_y,pos_err_m,yaw_err_deg\n' + '\n'.join(rows) + '\n')
    json.dump(s, open(out + '.tmp', 'w')); __import__('os').replace(out + '.tmp', out)


if __name__ == '__main__':
    main()
