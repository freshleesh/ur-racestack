"""GLIM mapping trajectory (lidar poses, .work/dump/traj_lidar.txt) -> gt/<bag>_gt.npz in base_link (GLIM map frame).
    python3 -m locest.glim_gt <bag> <traj_lidar.txt> [stamp_offset_s=0.09]
lidar -> base: livox_frame in base_link (0.189, 0.005, yaw from /tf_static), GLIM stamps + offset (as for 1425)."""
import math, os, sys
import numpy as np
L = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def main(bag, traj, off=0.09, lx=0.189, ly=0.005, lyaw=-0.015):
    A = np.loadtxt(traj)
    t = A[:, 0] + off; qx, qy, qz, qw = A[:, 4], A[:, 5], A[:, 6], A[:, 7]
    yl = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    yb = yl - lyaw                                            # base yaw = lidar yaw - mount yaw
    x = A[:, 1] - (np.cos(yb) * lx - np.sin(yb) * ly); y = A[:, 2] - (np.sin(yb) * lx + np.cos(yb) * ly)
    n = len(t)
    np.savez(os.path.join(L, 'gt', bag + '_gt.npz'), t=t, x=x, y=y, yaw=np.arctan2(np.sin(yb), np.cos(yb)),
             fit=np.ones(n), conv=np.ones(n, bool), valid=np.ones(n, bool))
    print(f'{bag}: {n} poses, {t[-1]-t[0]:.1f} s, path {np.sum(np.hypot(np.diff(x), np.diff(y))):.0f} m')

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], *(float(a) for a in sys.argv[3:4]))
