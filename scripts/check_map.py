#!/usr/bin/env python3
"""Compare the SLAM map with the true layout: overlay image + wall-fit numbers."""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as mp
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

sys.path.insert(0, 'src/wh_bench')
from wh_bench.layout import Layout  # noqa: E402

meta = yaml.safe_load(open('src/wh_nav/maps/warehouse.yaml'))
img = np.array(Image.open('src/wh_nav/maps/' + meta['image']))
res, (ox, oy, _) = meta['resolution'], meta['origin']
h, w = img.shape
lay = Layout.load('src/wh_world/config/layout.yaml')

# Occupied map cells -> world points; distance to nearest true obstacle.
rows, cols = np.nonzero(img < 50)
xs = ox + (cols + 0.5) * res
ys = oy + (h - rows - 0.5) * res
d = np.array([lay.clearance(x, y) for x, y in zip(xs, ys)])
free_rows, free_cols = np.nonzero(img > 250)
fx = ox + (free_cols + 0.5) * res
fy = oy + (h - free_rows - 0.5) * res
inside = sum(1 for x, y in zip(fx[::7], fy[::7]) if lay.clearance(x, y) == 0.0)
lines = [
    'v2 map check: slam_toolbox map vs true layout (SIMULATED)',
    f'map size {w}x{h} cells at {res} m',
    f'occupied cells: {len(d)}; distance to nearest true obstacle surface:',
    f'  median {np.median(d):.3f} m, 95th pct {np.percentile(d, 95):.3f} m, max {d.max():.3f} m',
    f'  share within 0.10 m: {100 * np.mean(d <= 0.10):.1f} %',
    f'free cells (1 in 7 sampled) lying inside true obstacles: {inside}',
]
print('\n'.join(lines))
open('data/v2_map.txt', 'w').write('\n'.join(lines) + '\n')

fig, ax = plt.subplots(figsize=(11, 7.6))
ax.imshow(img, cmap='gray', extent=(ox, ox + w * res, oy, oy + h * res))
for x0, y0, x1, y1 in lay.obstacles:
    ax.add_patch(mp.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='tab:red', lw=0.8))
ax.set_title('v2: SLAM map (grey) with the true layout outlined (red), simulated')
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
fig.tight_layout()
fig.savefig('docs/img/v2_map.png', dpi=110)
