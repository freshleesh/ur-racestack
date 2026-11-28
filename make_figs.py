import glob, json, os
import numpy as np, yaml
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
os.makedirs('page', exist_ok=True)
meta = yaml.safe_load(open('../carto_ds/out/ref.yaml')); res, org = meta['resolution'], meta['origin']
walls = np.flipud(np.array(Image.open('../carto_ds/out/ref.pgm').convert('L')) < 128)
H, W = walls.shape; ext = [org[0], org[0] + W * res, org[1], org[1] + H * res]
bags = sorted(os.path.basename(f)[:-5] for f in glob.glob('out/rec_*.json'))
fig, axs = plt.subplots(3, 3, figsize=(15, 12), constrained_layout=True)
for ax, b in zip(axs.flat, bags):
    ax.imshow(np.where(walls, 0.15, 1.0), cmap='gray', origin='lower', extent=ext, vmin=0, vmax=1)
    Z = np.load(f'out/{b}.npz'); S = json.load(open(f'out/{b}.json'))
    if 'x' in Z:
        T = np.load(f'out/{b}_tags.npz'); mv = Z['v'] > 0.3
        sc = ax.scatter(Z['x'][mv], Z['y'][mv], c=Z['v'][mv], s=3, cmap='turbo', vmin=0, vmax=6.5)
        bad = mv & ~T['gt']
        ax.scatter(Z['x'][bad], Z['y'][bad], s=14, facecolors='none', edgecolors='red', linewidths=0.8)
    else:
        ax.text(0.5, 0.5, 'no KISS in bag\n(RC drive)', transform=ax.transAxes, ha='center', va='center', fontsize=13, color='0.3')
    m = S.get('motion', {})
    ax.set_title(f"{b}  {S['duration_s']:.0f} s, v max {m.get('v_max', 0):.1f} m/s", fontsize=10)
    ax.set_xlim(-15.5, 2.5); ax.set_ylim(-1.5, 10); ax.set_aspect('equal'); ax.tick_params(labelsize=7)
fig.colorbar(sc, ax=axs, shrink=0.5, label='speed [m/s] (red circle = not usable as ground truth)')
fig.savefig('page/trajectories.png', dpi=80)
# time series of the stress bags
fig, axs = plt.subplots(4, 1, figsize=(13, 9), sharex=False, constrained_layout=True)
for ax, b in zip(axs, ['rec_1121_2104', 'rec_1121_2059', 'rec_1121_2043', 'rec_1121_2026']):
    Z = np.load(f'out/{b}.npz'); t = Z['t']
    ax.plot(t, Z['v'], lw=1, label='wheel speed [m/s]')
    ax.plot(t, np.abs(Z['yaw_rate']), lw=1, label='|yaw rate| [rad/s]')
    if 'fit' in Z: ax.plot(t, Z['fit'] * 6, lw=1, label='scan-map fit x6')
    if 'kiss_age' in Z: ax.plot(t, np.clip(Z['kiss_age'], 0, 0.4) * 15, lw=1, label='KISS age x15 [s]')
    ax.set_title(b, fontsize=10); ax.set_ylim(0, 9); ax.grid(alpha=0.3)
axs[0].legend(ncol=4, fontsize=8, loc='upper right')
fig.savefig('page/timeseries.png', dpi=80)
print('ok', os.listdir('page'))
