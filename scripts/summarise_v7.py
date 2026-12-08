#!/usr/bin/env python3
"""v7 table and plot: my dispatcher vs Open-RMF's default bidding, battery on.

    summarise_v7.py <out.txt> <out.png> <set> [<set> ...]

<set> = a tag prefix, e.g. v7rmf or v7mine (or final7rmf); reads
data/logs/<set>_s<seed>_orders_n6_rep1.json for every seed present.
Adds battery numbers from the fleet state RMF reported (_fleet.csv) and the
adapter's events: lowest charge, charging robot-time, charges, flat robots.
"""
import csv
import glob
import json
import os
import re
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, 'scripts')
from summarise_v6 import ROWS, fmt, run  # noqa: E402

NAMES = {'rmf': 'RMF default (bidding)', 'mine': 'mine (lookahead + cap 3)',
         'minev2': 'mine, lookahead only',
         'minev1': 'mine, first design'}


def battery_stats(base, robots, t0, t1):
    """From the fleet state RMF reported once a second per robot.

    A robot parked on its charger is reported 'idle' while it charges, so
    charging is measured from the battery rising, not from the status.
    'charge_tasks' counts RMF's own charge trips (status 'charging')."""
    out = {'soc_min': float('nan'), 'soc_added': float('nan'),
           'charge_tasks': float('nan'), 'flat': 0}
    path = base + '_fleet.csv'
    if os.path.exists(path):
        rows = [r for r in csv.DictReader(open(path)) if t0 <= float(r['t']) <= t1
                and r['battery'] not in ('', 'None')]
        socs = [float(r['battery']) for r in rows]
        out['soc_min'] = min(socs) if socs else float('nan')
        added, tasks, last_soc, last_chg = 0.0, 0, {}, {}
        for r in rows:
            b, c = float(r['battery']), r['status'] == 'charging'
            if r['robot'] in last_soc:
                added += max(0.0, b - last_soc[r['robot']])
            tasks += c and not last_chg.get(r['robot'], False)
            last_soc[r['robot']], last_chg[r['robot']] = b, c
        out['soc_added'], out['charge_tasks'] = added, tasks
    ev = base + '_events.jsonl'
    if os.path.exists(ev):
        out['flat'] = sum(json.loads(line)['event'] == 'flat' for line in open(ev))
    return out


EXTRA = [('soc_min', 'lowest battery, any robot', '{:.2f}'),
         ('soc_added', 'charge put back, all robots (batteries)', '{:.2f}'),
         ('charge_tasks', "RMF's charge trips", '{:.1f}'),
         ('flat', 'robots with a flat battery', '{:.1f}'),
         ('refusals', 'orders refused by RMF', '{:.1f}')]


def load(prefix):
    runs = {}
    for p in sorted(glob.glob(f'data/logs/{prefix}_s*_orders_n6_rep1.json')):
        seed = int(re.search(r'_s(\d+)_orders', p).group(1))
        d = json.load(open(p))
        s = run(p)
        s.update(battery_stats(p[:-5], d['robots'], d['t0'], d['t1']))
        s['refusals'] = sum(o.get('refusals', 0) for o in d['orders'])
        runs[seed] = s
    return runs


def main():
    out_txt, out_png, sets = sys.argv[1], sys.argv[2], sys.argv[3:]
    res = {p: load(p) for p in sets}
    label = {p: NAMES.get(re.sub(r'^v?7?f?', '', p), p) for p in sets}
    w = 26
    lines = ['v7: my dispatcher vs Open-RMF default bidding, 6 robots, battery on '
             '(SIMULATED, headless)', '', 'Orders done per seed:']
    for p in sets:
        lines.append(f'  {label[p]:26s}' + '  '.join(
            f"s{s} {r['done']}/{r['orders']}" for s, r in sorted(res[p].items())))
    lines += ['', f"{'mean [min-max] over seeds':40s}" + ''.join(f'{label[p]:>{w}s}' for p in sets)]
    for k, name, f in ROWS + EXTRA:
        lines.append(f'{name:40s}' + ''.join(
            f'{fmt([v[k] for v in res[p].values()], f):>{w}s}' for p in sets))
    seeds = sorted(set.intersection(*(set(res[p]) for p in sets))) if sets else []
    if len(sets) == 2 and seeds:
        a, b = sets
        lines += ['', f'Paired by seed ({b} minus {a}):']
        for k, name, f in [ROWS[1], ROWS[2], ROWS[3], ROWS[5]]:
            diffs = [res[b][s][k] - res[a][s][k] for s in seeds]
            lines.append(f'  {name:38s}' + '  '.join(f'{d:+.1f}' for d in diffs))
    lines += ['', 'Battery: simulated in the fleet adapter (battery.py), scaled down so '
              'charging matters in a 30-min run. Charge put back = sum of every rise in '
              'reported battery (1.0 = one full battery). A robot parked on its charger is '
              "reported idle while it charges; RMF's charge trips = status 'charging'."]
    open(out_txt, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    panels = [('done', 'orders done'), ('order_time_mean_s', 'order time, mean (s)'),
              ('wait_mean_s', 'wait until a robot starts (s)'), ('contacts', 'robot-robot contacts'),
              ('soc_min', 'lowest battery')]
    fig, ax = plt.subplots(1, len(panels), figsize=(18, 4.0))
    colors = {'minev1': '#bdc1c6', 'minev2': '#8ab4f8', 'mine': '#1a73e8', 'rmf': '#188038'}
    allseeds = sorted(set().union(*(set(res[p]) for p in sets)))
    for a, (k, title) in zip(ax, panels):
        for i, p in enumerate(sets):
            for s, v in res[p].items():
                x = allseeds.index(s) * (len(sets) + 1) + i
                a.bar(x, v[k], color=colors.get(re.sub(r'^v?7?f?', '', p), '#5f6368'),
                      label=label[p] if s == allseeds[0] else None)
        if k == 'done':   # how many orders the scenario released, per seed
            for j, s in enumerate(allseeds):
                n = max(res[p][s]['orders'] for p in sets if s in res[p])
                x0 = j * (len(sets) + 1) - 0.5
                a.plot([x0, x0 + len(sets)], [n, n], color='black', lw=1.2,
                       label='orders released' if j == 0 else None)
        a.set_xticks([j * (len(sets) + 1) + (len(sets) - 1) / 2 for j in range(len(allseeds))])
        a.set_xticklabels([f'seed {s}' for s in allseeds])
        a.set_title(title, fontsize=10)
        a.spines[['top', 'right']].set_visible(False)
    h, l = ax[0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper center', ncol=len(l), fontsize=9, frameon=False,
               bbox_to_anchor=(0.5, 0.93))
    kind = 'held-out seeds' if min(allseeds) >= 100 else 'dev seeds'
    fig.suptitle(f'v7: my dispatcher vs RMF default, 6 robots, battery on, {kind} '
                 '(simulated, one run per seed)', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(out_png, dpi=120)


if __name__ == '__main__':
    main()
