#!/usr/bin/env python3
"""Plot benchmark goals on the map: reached (green) vs failed (red X).

Usage: plot_nav.py <title> <out.png> data/logs/<tag>_seed*.json
"""
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

title, out, paths = sys.argv[1], sys.argv[2], sys.argv[3:]
meta = yaml.safe_load(open('src/wh_nav/maps/warehouse.yaml'))
img = np.array(Image.open('src/wh_nav/maps/' + meta['image']))
res, (ox, oy, _) = meta['resolution'], meta['origin']
h, w = img.shape
fig, ax = plt.subplots(figsize=(11, 7.6))
ax.imshow(img, cmap='gray', extent=(ox, ox + w * res, oy, oy + h * res))
ok, bad = [], []
for p in paths:
    for g in json.load(open(p))['goals']:
        (ok if g['success'] else bad).append(g['goal'][:2])
if ok:
    ax.scatter(*zip(*ok), s=22, c='tab:green', label=f'reached ({len(ok)})')
if bad:
    ax.scatter(*zip(*bad), s=70, c='tab:red', marker='x', label=f'failed ({len(bad)})')
ax.set_title(title)
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.legend(loc='upper right')
fig.tight_layout()
fig.savefig(out, dpi=110)
