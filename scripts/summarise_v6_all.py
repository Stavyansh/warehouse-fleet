#!/usr/bin/env python3
"""v6 tables and plot: orders through Open-RMF's default allocation, with and
without the localisation check, seeds 1-3 (1 order/min for 20 min).

    summarise_v6_all.py <out.txt> <out.png>

Configs (tag -> data/logs/<tag>_s<seed>_orders_n6_rep1.json):
  v6_firstbase/v6dev  first baseline run, no fixes
  v6none              no fixes, run again in the final batch
  v6loc               localisation check + re-seed in the fleet adapter
  v6locbs             the check + AMCL beam skipping
"""
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, 'scripts')
from summarise_v6 import ROWS, fmt, run  # noqa: E402

CONFIGS = [('v6_firstbase/v6dev', 'no fixes (1st run)'), ('v6none', 'no fixes'),
           ('v6loc', 'loc. check'), ('v6locbs', 'loc. check + beam skip')]
SEEDS = (1, 2, 3)


def path(tag, s):
    return f'data/logs/{tag}_s{s}_orders_n6_rep1.json'


def main():
    out_txt, out_png = sys.argv[1], sys.argv[2]
    res = {}
    for tag, _ in CONFIGS:
        res[tag] = {s: run(path(tag, s)) for s in SEEDS if os.path.exists(path(tag, s))}
    w = 24
    lines = ['v6: 6 robots, orders through Open-RMF default allocation (SIMULATED, headless)',
             'Seeds 1-3, 1.0 order/min released for 1200 s, 600 s drain, 900 s limit per order.',
             '', 'Orders done per seed:']
    for tag, name in CONFIGS:
        r = res[tag]
        lines.append(f'  {name:26s}' + '  '.join(
            f"s{s} {r[s]['done']}/{r[s]['orders']}" if s in r else f's{s} n/a' for s in SEEDS))
    lines += ['', f"{'mean [min-max] over seeds':40s}" + ''.join(f'{n:>{w}s}' for _, n in CONFIGS)]
    for k, label, f in ROWS:
        lines.append(f'{label:40s}' + ''.join(
            f'{fmt([v[k] for v in res[t].values()], f):>{w}s}' for t, _ in CONFIGS))
    lines += ['', 'Lost = AMCL estimate > 1 m from Gazebo truth for >= 10 s (truth used for '
              'scoring only). Re-localisation needed = AMCL > 1 m or > 20 deg off when the '
              'check fired; right = new pose < 0.5 m and < 15 deg from truth.']
    open(out_txt, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    panels = [('done', 'orders done (of 13-20)'), ('stuck_episodes', 'stuck > 120 s'),
              ('lost_min', 'lost robot-time (min)'), ('order_time_mean_s', 'order time, mean (s)')]
    fig, ax = plt.subplots(1, len(panels), figsize=(15, 4.0))
    colors = ['#9aa0a6', '#5f6368', '#1a73e8', '#188038']
    for a, (k, title) in zip(ax, panels):
        for i, (tag, name) in enumerate(CONFIGS):
            for s, v in res[tag].items():
                a.bar((s - 1) * (len(CONFIGS) + 1) + i, v[k], color=colors[i],
                      label=name if s == 1 else None)
        a.set_xticks([(s - 1) * (len(CONFIGS) + 1) + 1.5 for s in SEEDS])
        a.set_xticklabels([f'seed {s}' for s in SEEDS])
        a.set_title(title, fontsize=10)
        a.spines[['top', 'right']].set_visible(False)
    fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=len(CONFIGS),
               fontsize=9, frameon=False, bbox_to_anchor=(0.5, 0.93))
    fig.suptitle('v6: orders through Open-RMF, 6 robots (simulated)', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(out_png, dpi=120)


if __name__ == '__main__':
    main()
