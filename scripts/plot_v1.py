#!/usr/bin/env python3
"""Top-down view of the warehouse with the v1 loop: odometry vs truth."""
import csv
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as mp
import matplotlib.pyplot as plt
import yaml

sys.path.insert(0, 'src/wh_bench')
from wh_bench.geometry import compose  # noqa: E402

lay = yaml.safe_load(open('src/wh_world/config/layout.yaml'))
fig, ax = plt.subplots(figsize=(11, 7.6))
W, H = lay['size']
ax.add_patch(mp.Rectangle((0, 0), W, H, fill=False, lw=2, ec='0.3'))
for x0, y0, x1, y1 in lay['racks']:
    ax.add_patch(mp.Rectangle((x0, y0), x1 - x0, y1 - y0, color='#3a5ba6'))
py, x = lay['partition_y'], 0.0
for a, b in sorted(lay['partition_openings']):
    ax.plot([x, a], [py, py], color='0.3', lw=3)
    x = b
ax.plot([x, W], [py, py], color='0.3', lw=3)
(nx0, nx1), (ny0, ny1) = lay['narrow_passage']['x'], lay['narrow_passage']['y']
for xx in (nx0, nx1):
    ax.plot([xx, xx], [ny0, ny1], color='0.3', lw=3)
for px, pyy in lay['pick_stations']:
    ax.add_patch(mp.Rectangle((px - .6, pyy - .6), 1.2, 1.2, color='#33b24d'))
for cx, cy in lay['chargers']:
    ax.add_patch(mp.Rectangle((cx - .45, cy - .45), .9, .9, color='#f2d81a'))
dx, dy = lay['dropoff']
ax.add_patch(mp.Rectangle((dx - .75, dy - .75), 1.5, 1.5, color='#d9731a'))
ow = lay['one_way']
ax.annotate('', xy=(ow['x'][1], 7.5), xytext=(ow['x'][0], 7.5),
            arrowprops=dict(arrowstyle='->', color='0.6', lw=1, ls='--'))
for tag, colour in (('ideal', 'tab:green'), ('realistic', 'tab:red')):
    rows = list(csv.DictReader(open(f'data/logs/v1_{tag}_run_1.csv')))
    tr = [(float(r['x']), float(r['y'])) for r in rows if r['source'] == 'truth']
    if tag == 'realistic':
        start = (tr[0][0], tr[0][1], 0.0)
        od = [compose(start, (float(r['x']), float(r['y']), 0.0))[:2]
              for r in rows if r['source'] == 'odom']
        ax.plot(*zip(*od), color='k', lw=1, ls=':', label='what odometry believed (both)')
    ax.plot(*zip(*tr), color=colour, lw=1.5, label=f'true path, {tag} calibration')
ax.text(dx, dy - 1.2, 'drop-off', ha='center', fontsize=8)
ax.text(13, 0.1, 'chargers', ha='center', fontsize=8)
ax.text(15, 19.6, 'pick stations', ha='center', fontsize=8)
ax.text(24.5, 6.0, 'narrow\npassage', ha='center', fontsize=8)
ax.text(14, 7.75, 'one-way aisle', ha='center', fontsize=7, color='0.4')
ax.set_aspect('equal')
ax.set_xlim(-0.5, W + 0.5)
ax.set_ylim(-0.5, H + 0.5)
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.set_title('v1: warehouse layout and one odometry loop (simulated)')
ax.legend(loc='upper right', fontsize=8)
fig.tight_layout()
fig.savefig('docs/img/v1_loop.png', dpi=110)
