#!/usr/bin/env python3
"""Summarise v6 order runs (orders through Open-RMF's default allocation).

    summarise_v6.py <out.txt> <run.json> [run.json ...]

Per run: orders done, orders per hour, order time (mean, 95th pct), wait
until a robot starts, robot idle share, distance, stuck robots (deadlock
proxy), RMF traffic conflicts (negotiations) and failed negotiations,
robot-robot contacts and near misses, real-time factor. Then mean [min-max]
over the runs.
"""
import json
import re
import statistics as st
import sys


sys.path.insert(0, 'scripts')
sys.path.insert(0, 'src/wh_bench')
sys.path.insert(0, 'src/wh_fleet')
from summarise_v5 import load_tracks  # noqa: E402
from wh_bench.fleet_metrics import episodes, pair_gaps  # noqa: E402
import math  # noqa: E402
import os  # noqa: E402

from wh_fleet.metrics import lost_episodes, order_summary  # noqa: E402

NEAR, CONTACT = 0.3, 0.02
NEG = re.compile(r'^\[rmf_traffic_schedule-\d+\] \[(\d+)\] Active negotiation')


def rmf_counts(log):
    ids, failed = set(), 0
    with open(log, errors='replace') as f:
        for line in f:
            m = NEG.match(line)
            if m:
                ids.add(m.group(1))
            elif 'Failed negotiation' in line:
                failed += 1
    return len(ids), failed


def yaw_err(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def truth_at(track, t):
    return min(track, key=lambda p: abs(p[0] - t)) if track else None


def reloc_stats(events_path, tracks):
    """Re-localisations by the adapter: how many, how many were needed (AMCL
    really > 1 m off), and how far the new pose was from the truth."""
    n = needed = correct = 0
    fix_err = []
    if not os.path.exists(events_path):
        return {'reloc': float('nan'), 'reloc_needed': float('nan'),
                'reloc_correct': float('nan'), 'reloc_err_m': float('nan')}
    for line in open(events_path):
        e = json.loads(line)
        if e['event'] != 'loc_search' or not e['lost']:
            continue
        p = truth_at(tracks.get(e['robot'], []), e['t'])
        if p is None:
            continue
        n += 1
        needed += (math.hypot(p[1] - e['pose'][0], p[2] - e['pose'][1]) > 1.0
                   or yaw_err(p[3], e['pose'][2]) > math.radians(20))
        err = math.hypot(p[1] - e['best'][0], p[2] - e['best'][1])
        correct += err < 0.5 and yaw_err(p[3], e['best'][2]) < math.radians(15)
        fix_err.append(err)
    return {'reloc': n, 'reloc_needed': needed, 'reloc_correct': correct,
            'reloc_err_m': st.mean(fix_err) if fix_err else float('nan')}


def run(path):
    d = json.load(open(path))
    tracks = load_tracks(path[:-5] + '_tracks.csv')
    s = order_summary(d['orders'], d['robots'], tracks, d['t0'], d['t1'])
    _, gaps = pair_gaps(tracks) if len(tracks) > 1 else (None, {})
    s['contacts'] = sum(episodes(g, CONTACT) for g in gaps.values())
    s['near_misses'] = sum(episodes(g, NEAR) for g in gaps.values())
    s['conflicts'], s['failed_negotiations'] = rmf_counts(path[:-5] + '_rmf.log')
    s['rtf'] = d['real_time_factor']
    amcl_path = path[:-5] + '_amcl.csv'
    if os.path.exists(amcl_path):
        est = load_tracks(amcl_path)
        lost = [ep for r in d['robots'] for ep in lost_episodes(est.get(r, []), tracks.get(r, []))]
        s['lost'] = len(lost)
        s['lost_min'] = sum(b - a for a, b in lost) / 60
    else:
        s['lost'] = s['lost_min'] = float('nan')
    s.update(reloc_stats(path[:-5] + '_events.jsonl', tracks))
    s['outcomes'] = {o: sum(r['outcome'] == o for r in d['orders'])
                     for o in sorted({r['outcome'] for r in d['orders']})}
    s['per_robot'] = {r: sum(o['robot'] == r and o['outcome'] == 'done' for o in d['orders'])
                      for r in d['robots']}
    return s


ROWS = [('orders', 'orders released', '{:.0f}'), ('done', 'orders done', '{:.0f}'),
        ('orders_per_hour', 'orders per hour', '{:.1f}'),
        ('order_time_mean_s', 'order time, mean (s)', '{:.0f}'),
        ('order_time_p95_s', 'order time, 95th pct (s)', '{:.0f}'),
        ('wait_mean_s', 'wait until robot starts (s)', '{:.0f}'),
        ('idle_share', 'robot idle share', '{:.2f}'),
        ('distance_m', 'distance, all robots (m)', '{:.0f}'),
        ('stuck_episodes', 'stuck >120 s on an order', '{:.1f}'),
        ('lost', 'robot lost (AMCL >1 m off >=10 s)', '{:.1f}'),
        ('lost_min', 'lost robot-time (min)', '{:.1f}'),
        ('reloc', 're-localisations by adapter', '{:.1f}'),
        ('reloc_needed', '... needed (AMCL >1 m or >20 deg off)', '{:.1f}'),
        ('reloc_correct', '... new pose right (<0.5 m, <15 deg)', '{:.1f}'),
        ('reloc_err_m', 're-seeded pose error (m)', '{:.2f}'),
        ('conflicts', 'RMF conflicts (negotiations)', '{:.1f}'),
        ('failed_negotiations', 'failed negotiations', '{:.1f}'),
        ('contacts', 'robot-robot contacts', '{:.1f}'),
        ('near_misses', 'near misses (<0.3 m)', '{:.1f}'),
        ('rtf', 'real-time factor', '{:.2f}')]


def fmt(vals, f):
    vals = [v for v in vals if v == v]
    if not vals:
        return 'n/a'
    m = f.format(st.mean(vals))
    return m if len(vals) == 1 else f'{m} [{f.format(min(vals))}-{f.format(max(vals))}]'


def main():
    out, paths = sys.argv[1], sys.argv[2:]
    runs = [run(p) for p in paths]
    lines = ['v6: orders through Open-RMF default allocation (SIMULATED, headless)', '']
    for p, r in zip(paths, runs):
        lines.append(f"{p.split('/')[-1]}: {r['done']}/{r['orders']} done {r['outcomes']}, "
                     f"per robot {list(r['per_robot'].values())}")
    lines += ['', f"{'mean [min-max] over runs':32s}{'':4s}"]
    for k, label, f in ROWS:
        lines.append(f'{label:32s}{fmt([r[k] for r in runs], f):>24s}')
    lines.append('')
    lines.append('Order time = release to drop-off done. Wait = release to RMF reporting the '
                 'order underway. Idle = robot-time not on an order (includes parking). '
                 'Stuck = an order underway but the robot moved < 0.5 m in 120 s.')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
