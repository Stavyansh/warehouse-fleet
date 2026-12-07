#!/usr/bin/env python3
"""v5 tables and plot: Open-RMF vs plain Nav2, head-on test and 6-robot fleet.

    summarise_v5_all.py <out.txt> <out.png>

Reads data/logs/v5headon_*_rep*.json and data/logs/v5fleet_s*_*_rep*.json.
"""
import csv
import glob
import json
import statistics as st
import sys

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, 'scripts')
from summarise_v5 import run_summary  # noqa: E402

DETOUR_M = 30.0     # a passage swap is ~11-16 m; the way round the west opening is ~50 m
MODES = ('nav2', 'rmf')
NAMES = {'nav2': 'plain Nav2', 'rmf': 'Open-RMF'}


def runs(pattern):
    return [p for p in sorted(glob.glob(pattern)) if not p.endswith('_v5summary.json')]


def resources(path):
    with open(path) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    idle = [r for r in rows if r['n_procs'] == 0] or rows[:1]
    busy = [r for r in rows if r['bench_mb'] > 0 and r['nav2_mb'] > 0]
    peak = max(r['nav2_mb'] for r in busy)
    busy = [r for r in busy if r['nav2_mb'] > 0.8 * peak]
    g = ('gz', 'nav2', 'robot', 'bench', 'rmf', 'other')
    return {'cpu_all': st.mean(sum(r[f'{k}_cpu'] for k in g) for r in busy) / 100,
            'cpu_rmf': st.mean(r['rmf_cpu'] for r in busy) / 100,
            'mb_rmf': st.mean(r['rmf_mb'] for r in busy),
            'ram_gb': (st.mean(r['sys_used_mb'] for r in busy)
                       - st.mean(r['sys_used_mb'] for r in idle)) / 1024}


def stuck_robots(path, tail=3):
    """Robots whose last `tail` tasks all ended without arriving (wedged for good)."""
    tasks = json.load(open(path))['tasks']
    n = 0
    for r in {t['robot'] for t in tasks}:
        mine = sorted((t for t in tasks if t['robot'] == r), key=lambda t: t['release_s'])
        n += len(mine) >= tail and all(t['outcome'] != 'done' for t in mine[-tail:])
    return n


def driven_km(path):
    from summarise_v5 import load_tracks, path_len
    return sum(path_len(t) for t in load_tracks(path[:-5] + '_tracks.csv').values()) / 1000


def fmt(vals, f='{:.1f}'):
    vals = [v for v in vals if v == v]
    if not vals:
        return 'n/a'
    m = f.format(st.mean(vals))
    return m if len(vals) == 1 else f'{m} [{f.format(min(vals))}-{f.format(max(vals))}]'


def main():
    out_txt, out_png = sys.argv[1:3]
    lines = ['v5: Open-RMF vs plain Nav2 (SIMULATED, headless Gazebo, same task lists)', '']
    # --- head-on ---------------------------------------------------------------
    head = {m: [run_summary(p) for p in runs(f'data/logs/v5headon_{m}_n2_rep*.json')]
            for m in MODES}
    lines.append('Head-on: 2 robots swap ends of the 1 m narrow passage, 6 swaps per run '
                 '(round 1 only places them).')
    lines.append(f"{'per run, mean [min-max]':34s}" + ''.join(f'{NAMES[m]:>26s}' for m in MODES))
    hrows = {}
    for m in MODES:
        swaps = [[rd for rd in r['rounds'] if rd['round'] > 0] for r in head[m]]
        hrows[m] = {
            'runs': [len(head[m])],
            'swaps completed': [sum(rd['all_done'] for rd in s) for s in swaps],
            'contacts': [sum(rd['contacts'] for rd in s) for s in swaps],
            'near misses (<0.3 m)': [r['near_misses'] for r in head[m]],
            'closest gap (m)': [min(rd['min_gap_m'] for rd in s) for s in swaps],
            'detours via west opening': [sum(p > DETOUR_M for rd in s for p in rd['paths_m'])
                                         for s in swaps],
            'time per swap (s)': [st.mean(rd['time_s'] for rd in s) for s in swaps],
            'stopped per robot per swap (s)': [st.mean(x for rd in s for x in rd['stopped_s'])
                                               for s in swaps],
        }
    for k in hrows['rmf']:
        f = '{:.2f}' if 'gap' in k else '{:.0f}' if k in ('runs',) else '{:.1f}'
        lines.append(f'{k:34s}' + ''.join(f'{fmt(hrows[m][k], f):>26s}' for m in MODES))
    lines.append('')
    # --- fleet -----------------------------------------------------------------
    fleet = {m: [(p, run_summary(p)) for p in runs(f'data/logs/v5fleet_s*_{m}_n6_rep*.json')]
             for m in MODES}
    lines.append('Fleet: 6 robots x 10 tasks each (random graph waypoints), seeds 1-3, '
                 '30 min limit per run, 300 s per task.')
    lines.append(f"{'per run, mean [min-max]':34s}" + ''.join(f'{NAMES[m]:>26s}' for m in MODES))
    frows = {}
    for m in MODES:
        res = [resources(p[:-5] + '_res.csv') for p, _ in fleet[m]]
        rs = [r for _, r in fleet[m]]
        frows[m] = {
            'runs': [len(rs)],
            'tasks done (of 60)': [r['done'] for r in rs],
            'robots stuck at end (of 6)': [stuck_robots(p) for p, _ in fleet[m]],
            'time per done task (s)': [r['time_per_task_s'] for r in rs],
            'stopped per task (s)': [r['stopped_per_task_s'] for r in rs],
            'path per task (m)': [r['path_per_task_m'] for r in rs],
            'robot-robot contacts': [r['contacts'] for r in rs],
            'contacts per km driven': [r['contacts'] / driven_km(p) for p, r in fleet[m]],
            'near misses (<0.3 m)': [r['near_misses'] for r in rs],
            'distance driven, all robots (km)': [driven_km(p) for p, _ in fleet[m]],
            'real-time factor': [r['real_time_factor'] for r in rs],
            'CPU, all (cores)': [x['cpu_all'] for x in res],
            'CPU, RMF incl. adapter (cores)': [x['cpu_rmf'] for x in res],
            'RAM used vs idle (GB)': [x['ram_gb'] for x in res],
        }
    for k in frows['rmf']:
        f = '{:.2f}' if ('gap' in k or 'factor' in k or 'km' in k or 'CPU' in k or 'RAM' in k) \
            else '{:.0f}' if k == 'runs' else '{:.1f}'
        lines.append(f'{k:34s}' + ''.join(f'{fmt(frows[m][k], f):>26s}' for m in MODES))
    outcomes = {m: {} for m in MODES}
    for m in MODES:
        for _, r in fleet[m]:
            for o, c in r['outcomes'].items():
                outcomes[m][o] = outcomes[m].get(o, 0) + c
    lines.append('task outcomes, all runs: ' + '; '.join(f'{NAMES[m]} {outcomes[m]}' for m in MODES))
    lines.append('Stuck = last 3 tasks all failed or timed out. A stuck plain-Nav2 robot fails every '
                 'later goal at once and stops moving, so it adds no more contacts.')
    lines.append('Contact = robot outlines within 0.02 m. Detour = a swap task whose true path '
                 f'exceeded {DETOUR_M:.0f} m.')
    lines += ['', 'RMF tuning, seed 3 only, one run each (6 robots):',
              f"{'config':44s}{'done':>6s}{'s/task':>8s}{'stopped':>9s}{'contacts':>10s}{'near':>6s}"]
    for label, pth in (('initial: 0.55 m/s plan speed, vicinity 0.65 m',
                        'data/logs/v5cfg0_s3_rmf_n6_rep1.json'),
                       ('plan speed = Nav2 max (0.8 m/s)', 'data/logs/v5fixspeed_s3_rmf_n6_rep1.json'),
                       ('+ vicinity 1.2 m', 'data/logs/v5fixvic_s3_rmf_n6_rep1.json')):
        r = run_summary(pth)
        lines.append(f"{label:44s}{r['done']:6d}{r['time_per_task_s']:8.1f}"
                     f"{r['stopped_per_task_s']:9.1f}{r['contacts']:10d}{r['near_misses']:6d}")
    lines.append('Vicinity 1.2 m looked good on seed 3 but over seeds 1-3 it gave deadlocks '
                 '(failed negotiations per run: ' + ', '.join(
                     str(sum('Failed negotiation' in ln for ln in open(f)))
                     for f in sorted(glob.glob('data/logs/v5_vic12/v5fleet_s*_rmf_n6_rep1_rmf.log')))
                 + '; tasks done: ' + ', '.join(
                     str(run_summary(f)['done'])
                     for f in sorted(glob.glob('data/logs/v5_vic12/v5fleet_s*_rmf_n6_rep1.json')))
                 + ' of 60), so the final setting keeps 0.65 m and only the speed fix.')
    open(out_txt, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    fig, ax = plt.subplots(1, 4, figsize=(14, 3.6))
    cols = {'nav2': '#c4572a', 'rmf': '#2f6db5'}
    panels = [(hrows, 'closest gap (m)', 'head-on: closest gap (m)'),
              (frows, 'contacts per km driven', '6 robots: contacts per km driven'),
              (frows, 'tasks done (of 60)', '6 robots: tasks done (of 60)'),
              (frows, 'time per done task (s)', '6 robots: time per task (s)')]
    for a, (rows, k, title) in zip(ax, panels):
        for i, m in enumerate(MODES):
            v = [x for x in rows[m][k] if x == x]
            if not v:
                continue
            a.bar(i, np.mean(v), color=cols[m], width=0.6)
            a.plot([i] * len(v), v, 'k.', ms=6)
        a.set_xticks(range(len(MODES)), [NAMES[m] for m in MODES])
        a.set_title(title, fontsize=10)
        a.grid(axis='y', alpha=0.3)
    fig.suptitle('v5 Open-RMF vs plain Nav2, simulated (bars: mean; dots: runs)')
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)


if __name__ == '__main__':
    main()
