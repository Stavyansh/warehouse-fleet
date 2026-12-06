#!/usr/bin/env python3
"""v4 table and plot: fleet size vs success, robot contacts, CPU and RAM.

    summarise_fleet_all.py <out.txt> <out.png> data/logs/v4*_n*_seed*.json
"""
import json
import re
import statistics as st
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

out_txt, out_png, paths = sys.argv[1], sys.argv[2], sys.argv[3:]
by_n = defaultdict(list)
for p in paths:
    if re.search(r'_seed\d+\.json$', p):
        s = json.load(open(p))
        by_n[s['robots']].append(s)

ROWS = [('success_rate', 'goals reached', lambda v: f'{v:.0%}'),
        ('mean_time_s', 'time per reached goal (s)', lambda v: f'{v:.1f}'),
        ('contacts', 'robot-robot contacts per run', lambda v: f'{v:.1f}'),
        ('near_misses', 'near misses (<0.3 m) per run', lambda v: f'{v:.1f}'),
        ('loc_err_mean_m', 'localisation error mean (m)', lambda v: f'{v:.2f}'),
        ('loc_err_max_m', 'localisation error max (m)', lambda v: f'{v:.1f}'),
        ('real_time_factor', 'real-time factor', lambda v: f'{v:.2f}'),
        ('cpu_ros_total', 'CPU, all (% of one core)', lambda v: f'{v:.0f}'),
        ('cpu_gz', 'CPU, Gazebo', lambda v: f'{v:.0f}'),
        ('cpu_nav2', 'CPU, Nav2 (all robots)', lambda v: f'{v:.0f}'),
        ('sys_used_delta_mb', 'RAM, system used vs idle (MB)', lambda v: f'{v:.0f}'),
        ('mb_nav2', 'RAM, Nav2 containers RSS (MB)', lambda v: f'{v:.0f}')]
ns = sorted(by_n)
lines = ['v4: fleet size vs goals, contacts, CPU and RAM (SIMULATED)',
         '10 seeded random goals per robot, all robots at once, no traffic control; '
         'headless Gazebo Harmonic; AMD Ryzen 7 7840HS (16 threads), 14 GB RAM.',
         'Cells: mean over seeds [min-max]. Seeds per N: '
         + ', '.join(f'N={n}: {len(by_n[n])}' for n in ns),
         f"{'metric':32s}" + ''.join(f'{"N=" + str(n):>20s}' for n in ns)]
for k, name, f in ROWS:
    cells = []
    for n in ns:
        v = [s.get(k, 0 if k in ('contacts', 'near_misses') else float('nan')) for s in by_n[n]]
        cells.append(f(st.mean(v)) + (f' [{f(min(v))}-{f(max(v))}]' if len(v) > 1 else ''))
    lines.append(f'{name:32s}' + ''.join(f'{c:>20s}' for c in cells))
lines.append('N=8 is a single stress run. Contact = robot outlines within 0.02 m.')
open(out_txt, 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))

fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
def series(k, scale=1.0):
    return [st.mean(s.get(k, 0) for s in by_n[n]) * scale for n in ns], \
           [min(s.get(k, 0) for s in by_n[n]) * scale for n in ns], \
           [max(s.get(k, 0) for s in by_n[n]) * scale for n in ns]
for a, (k, scale, title) in zip(ax, [('success_rate', 100, 'goals reached (%)'),
                                     ('contacts', 1, 'robot-robot contacts per run'),
                                     ('cpu_ros_total', 0.01, 'CPU (cores)')]):
    m, lo, hi = series(k, scale)
    a.plot(ns, m, 'o-', color='#2f6db5')
    a.fill_between(ns, lo, hi, color='#2f6db5', alpha=0.2)
    a.set_title(title); a.set_xlabel('robots'); a.set_xticks(ns); a.grid(alpha=0.3)
m, _, _ = series('sys_used_delta_mb', 1 / 1024)
ax2 = ax[2].twinx(); ax2.plot(ns, m, 's--', color='#c4572a'); ax2.set_ylabel('RAM GB (dashed)')
ax[2].axhline(16, color='grey', lw=0.8, ls=':'); ax[2].text(1, 15.3, 'machine: 16 threads', color='grey', fontsize=8)
fig.suptitle('v4 fleet scaling, simulated (shaded: min-max over seeds; N=8 one run)')
fig.tight_layout(); fig.savefig(out_png, dpi=120)
