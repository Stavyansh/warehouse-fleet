#!/usr/bin/env python3
"""v8 table and plot: injected failures, failure monitor off vs on.

    summarise_v8.py <out.txt> <out.png> <off set> <on set>

<set> = a tag prefix, e.g. v8off or v8on; reads
data/logs/<set>_s<seed>_orders_n6_rep1.json for every seed present.

Per injected failure (simulated; truth is used for scoring only):
  detect     injection -> the monitor reports the robot failed
  reassign   injection -> the robot's order is given to another robot
  order      what became of the order the robot was doing
  back       injection -> the robot is in service again: for a drive fault,
             it moves again; for a kidnap, AMCL within 0.5 m of the truth for
             10 s; for a battery fault, charged back to 0.3 (or flat: never)
"""
import csv
import json
import math
import os
import re
import sys
from glob import glob

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, 'scripts')
from summarise_v6 import ROWS, fmt, run  # noqa: E402
from summarise_v7 import battery_stats  # noqa: E402

TYPES = ['drive', 'kidnap', 'battery']
TYPE_NAME = {'drive': 'drive fault (stuck)', 'kidnap': 'kidnap (lost)',
             'battery': 'battery fault'}


def tracks_csv(path):
    out = {}
    if os.path.exists(path):
        for r in csv.DictReader(open(path)):
            out.setdefault(r['robot'], []).append(
                (float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    return out


def at(track, t):
    """Last sample at or before t."""
    best = None
    for s in track:
        if s[0] > t:
            break
        best = s
    return best


def loc_ok_after(est, truth, t, err=0.5, hold=10.0):
    """First time >= t from which AMCL stays within `err` m of the truth for `hold` s."""
    start = None
    for s in est:
        if s[0] < t:
            continue
        tr = at(truth, s[0])
        if tr is None:
            continue
        good = math.hypot(s[1] - tr[1], s[2] - tr[2]) < err
        if good:
            start = s[0] if start is None else start
            if s[0] - start >= hold:
                return start
        else:
            start = None
    return None


def moved_after(track, t, m=0.3):
    """First time after t the robot is `m` metres from where it was at t."""
    p = at(track, t)
    if p is None:
        return None
    for s in track:
        if s[0] > t and math.hypot(s[1] - p[1], s[2] - p[2]) >= m:
            return s[0]
    return None


def per_failure(base, d):
    truth = tracks_csv(base + '_tracks.csv')
    est = tracks_csv(base + '_amcl.csv')
    events = ([json.loads(line) for line in open(base + '_events.jsonl')]
              if os.path.exists(base + '_events.jsonl') else [])
    fleet = list(csv.DictReader(open(base + '_fleet.csv'))) if os.path.exists(
        base + '_fleet.csv') else []
    health = d.get('health', [])
    orders = {o['id']: o for o in d['orders']}
    out = []
    for inj in d.get('injections', []):
        r, t, kind = inj['robot'], inj['t'], inj['type']
        rec = {'type': kind, 'robot': r, 't': t, 'ok': inj.get('ok'), 'order': inj.get('order')}
        fail = next((h for h in health if h['robot'] == r and h['event'] == 'failed'
                     and h['t'] >= t - 1.0), None)
        rec['detect_s'] = fail['t'] - t if fail else None
        rec['reason'] = fail['reason'] if fail else None
        o = orders.get(inj.get('order'))
        rec['order_outcome'] = o['outcome'] if o else None
        later = [a for a in (o or {}).get('assignments', []) if a[0] >= t and a[1] != r]
        rec['reassign_s'] = later[0][0] - t if later else None
        rec['order_finish_s'] = (o['finish_s'] - t if o and o['outcome'] == 'done'
                                 and o.get('finish_s') else None)
        if kind == 'drive':
            m = moved_after(truth.get(r, []), inj.get('clear_at', t))
            rec['back_s'] = m - t if m else None
        elif kind == 'kidnap':
            ok = loc_ok_after(est.get(r, []), truth.get(r, []), t + 1.0)
            rec['back_s'] = ok - t if ok else None
            wrong = 0
            for e in events:
                if e.get('robot') != r or e['t'] < t:
                    continue
                pose = (e.get('to') if e['event'] == 'relocalised' else
                        e.get('best') if e['event'] == 'global_search' and e.get('unique')
                        else None)
                tr = at(truth.get(r, []), e['t'])
                if pose and tr and math.hypot(pose[0] - tr[1], pose[1] - tr[2]) > 1.0:
                    wrong += 1
            rec['wrong_seeds'] = wrong
        elif kind == 'battery':
            rec['flat'] = any(e['event'] == 'flat' and e.get('robot') == r and e['t'] >= t
                              for e in events)
            back = next((float(f['t']) for f in fleet if f['robot'] == r
                         and float(f['t']) > t + 2.0     # the row logged at t is pre-fault
                         and f['battery'] not in ('', 'None') and float(f['battery']) >= 0.3),
                        None)
            rec['back_s'] = back - t if back else None
        rec['alarm_t'] = fail['t'] if fail else None
        out.append(rec)
    return out


def other_alarms(base, d, failures):
    """Monitor alarms no injection caused, each scored against the truth (simulated).
    Lost is real if the pose the monitor itself scored was > 0.3 m or > 10 deg
    off the truth in most of the 10 s before the alarm (a 10 deg error moves a
    beam end 0.5 m at 3 m range: the fit cannot be good). Not AMCL's published
    pose: AMCL publishes only when it updates, so a still robot's is stale.
    Stuck is real if the robot moved < 0.5 m in the 50 s before; battery is
    always real (the state of charge is simulated)."""
    truth = tracks_csv(base + '_tracks.csv')
    events = ([json.loads(line) for line in open(base + '_events.jsonl')]
              if os.path.exists(base + '_events.jsonl') else [])
    used = {(f['robot'], f['alarm_t']) for f in failures}
    out = []
    for h in d.get('health', []):
        if h['event'] != 'failed' or (h['robot'], h['t']) in used:
            continue
        r, t, real = h['robot'], h['t'], None
        g = at(truth.get(r, []), t)
        if h['reason'] == 'lost':
            off = []
            for e in events:
                if e.get('robot') == r and e['event'] == 'loc' and t - 10.0 <= e['t'] <= t:
                    tr, p = at(truth.get(r, []), e['t']), e['pose']
                    if tr:
                        dyaw = abs((p[2] - tr[3] + math.pi) % (2 * math.pi) - math.pi)
                        off.append(math.hypot(p[0] - tr[1], p[1] - tr[2]) > 0.3
                                   or dyaw > math.radians(10))
            real = sum(off) > len(off) / 2 if off else None
        elif h['reason'] == 'stuck' and g:
            span = [s for s in truth.get(r, []) if t - 50.0 <= s[0] <= t]
            real = max(math.hypot(s[1] - g[1], s[2] - g[2]) for s in span) < 0.5
        elif h['reason'] in ('battery', 'flat'):
            real = True
        out.append({'robot': r, 't': t, 'reason': h['reason'], 'real': real})
    return out


def load(prefix):
    runs = {}
    for p in sorted(glob(f'data/logs/{prefix}_s*_orders_n6_rep1.json')):
        seed = int(re.search(r'_s(\d+)_orders', p).group(1))
        d = json.load(open(p))
        s = run(p)
        s.update(battery_stats(p[:-5], d['robots'], d['t0'], d['t1']))
        s['failures'] = per_failure(p[:-5], d)
        s['other_alarms'] = other_alarms(p[:-5], d, s['failures'])
        s['reassigned'] = sum(len(o.get('reassigned', [])) for o in d['orders'])
        runs[seed] = s
    return runs


def secs(v):
    return '-' if v is None else f'{v:.0f}'


def mean_of(vals):
    vals = [v for v in vals if v is not None]
    return sum(vals) / len(vals) if vals else None


def main():
    # Optional: two set labels and a title, to compare two monitor-on sets
    # (e.g. old vs new lidar); then alarms are listed for both sets.
    out_txt, out_png, off, on = sys.argv[1:5]
    custom = len(sys.argv) >= 8
    res = {p: load(p) for p in (off, on)}
    label = ({off: sys.argv[5], on: sys.argv[6]} if custom
             else {off: 'monitor off', on: 'monitor on'})
    head = sys.argv[7] if custom else 'v8: injected failures, failure monitor off vs on'
    w = 22
    lines = [f'{head}, my dispatcher, 6 robots '
             '(SIMULATED, headless)', '', 'Orders done per seed:']
    for p in (off, on):
        lines.append(f'  {label[p]:12s}' + '  '.join(
            f"s{s} {r['done']}/{r['orders']}" for s, r in sorted(res[p].items())))
    lines += ['', f"{'mean [min-max] over seeds':40s}" + ''.join(f'{label[p]:>{w}s}'
                                                                 for p in (off, on))]
    extra = [('reassigned', 'orders reassigned', '{:.1f}'),
             ('soc_min', 'lowest battery, any robot', '{:.2f}'),
             ('flat', 'robots with a flat battery', '{:.1f}')]
    for k, name, f in ROWS + extra:
        lines.append(f'{name:40s}' + ''.join(
            f'{fmt([v[k] for v in res[p].values()], f):>{w}s}' for p in (off, on)))
    lines += ['', 'Per injected failure (s after the injection; - = never):',
              f"  {'set':12s}{'seed':>5s} {'type':9s}{'robot':>8s}{'detect':>8s}"
              f"{'reassign':>9s}{'order':>12s}{'done at':>8s}{'back':>7s}  notes"]
    for p in (off, on):
        for s, r in sorted(res[p].items()):
            for f in r['failures']:
                note = []
                if not f['ok']:
                    note.append('INJECTION FAILED')
                if f['type'] == 'kidnap':
                    note.append(f"wrong re-seeds {f['wrong_seeds']}")
                if f['type'] == 'battery':
                    note.append('went flat' if f['flat'] else 'not flat')
                if f['reason'] and f['reason'] != {'drive': 'stuck', 'kidnap': 'lost',
                                                   'battery': 'battery'}[f['type']]:
                    note.append(f"reported as {f['reason']}")
                lines.append(f"  {label[p]:12s}{s:>5d} {f['type']:9s}{f['robot']:>8s}"
                             f"{secs(f['detect_s']):>8s}{secs(f['reassign_s']):>9s}"
                             f"{str(f['order_outcome']):>12s}{secs(f['order_finish_s']):>8s}"
                             f"{secs(f['back_s']):>7s}  {', '.join(note)}")
    lines += ['', 'Mean per failure type (over seeds; orders done = affected orders finished):']
    for kind in TYPES:
        for p in (off, on):
            fs = [f for r in res[p].values() for f in r['failures'] if f['type'] == kind]
            if not fs:
                continue
            done = sum(f['order_outcome'] == 'done' for f in fs)
            lines.append(f"  {TYPE_NAME[kind]:22s}{label[p]:12s} affected orders done "
                         f"{done}/{len(fs)}, detect {secs(mean_of([f['detect_s'] for f in fs]))} s, "
                         f"reassign {secs(mean_of([f['reassign_s'] for f in fs]))} s, "
                         f"back in service {secs(mean_of([f['back_s'] for f in fs]))} s "
                         f"({sum(f['back_s'] is not None for f in fs)}/{len(fs)})")
    lines += ['', 'Alarms no injection caused (real = the truth agrees; scored after the run):']
    for p, s, r in [(p, s, r) for p in ((off, on) if custom else (on,))
                    for s, r in sorted(res[p].items())]:
        al = r['other_alarms']
        desc = ', '.join(f"{a['robot']} {a['reason']} at {a['t']:.0f} s "
                         f"({'real' if a['real'] else 'FALSE' if a['real'] is False else '?'})"
                         for a in al)
        lines.append(f"  {label[p]:12s}{s:>5d}  {len(al)} alarms" + (f": {desc}" if al else ''))
    open(out_txt, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    seeds = sorted(set(res[off]) | set(res[on]))
    colors = {off: '#9aa0a6', on: '#1a73e8'}
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.0))
    for i, p in enumerate((off, on)):
        xs = [j * 3 + i for j in range(len(seeds))]
        ax[0].bar(xs, [res[p][s]['done'] if s in res[p] else 0 for s in seeds],
                  color=colors[p], label=label[p])
    for j, s in enumerate(seeds):
        n = max(res[p][s]['orders'] for p in (off, on) if s in res[p])
        ax[0].plot([j * 3 - 0.5, j * 3 + 1.5], [n, n], color='black', lw=1.2,
                   label='orders released' if j == 0 else None)
    ax[0].set_xticks([j * 3 + 0.5 for j in range(len(seeds))])
    ax[0].set_xticklabels([f'seed {s}' for s in seeds])
    ax[0].set_title('orders done', fontsize=10)
    for i, p in enumerate((off, on)):
        fs = [[f for r in res[p].values() for f in r['failures'] if f['type'] == k]
              for k in TYPES]
        if custom:   # robot-robot contacts per seed
            ax[1].bar([j * 3 + i for j in range(len(seeds))],
                      [res[p][s]['contacts'] if s in res[p] else 0 for s in seeds],
                      color=colors[p])
        else:
            ax[1].bar([k * 3 + i for k in range(3)],
                      [sum(f['order_outcome'] == 'done' for f in g) for g in fs],
                      color=colors[p])
        ax[2].bar([k * 3 + i for k in range(3)],
                  [mean_of([f['back_s'] for f in g]) or 0 for g in fs], color=colors[p])
    for a, title in ((ax[1], 'orders of the failed robot, finished'),
                     (ax[2], 'robot back in service after (s)')):
        a.set_xticks([k * 3 + 0.5 for k in range(3)])
        a.set_xticklabels([TYPE_NAME[k] for k in TYPES], fontsize=8)
        a.set_title(title, fontsize=10)
    injected = any(r['failures'] for p in (off, on) for r in res[p].values())
    if custom:
        ax[1].set_xticks([j * 3 + 0.5 for j in range(len(seeds))])
        ax[1].set_xticklabels([f'seed {s}' for s in seeds])
        ax[1].set_title('robot-robot contacts', fontsize=10)
    if custom and not injected:   # no failures to show: near misses per seed instead
        ax[2].clear()
        for i, p in enumerate((off, on)):
            ax[2].bar([j * 3 + i for j in range(len(seeds))],
                      [res[p][s]['near_misses'] if s in res[p] else 0 for s in seeds],
                      color=colors[p])
        ax[2].set_xticks([j * 3 + 0.5 for j in range(len(seeds))])
        ax[2].set_xticklabels([f'seed {s}' for s in seeds])
        ax[2].set_title('near misses (< 0.3 m)', fontsize=10)
    for a in ax:
        a.spines[['top', 'right']].set_visible(False)
    h, lab = ax[0].get_legend_handles_labels()
    fig.legend(h, lab, loc='upper center', ncol=len(lab), fontsize=9, frameon=False,
               bbox_to_anchor=(0.5, 0.93))
    kind = 'held-out seeds' if min(seeds) >= 100 else 'dev seeds'
    what = ('one drive fault, one kidnap and one battery fault per run' if injected
            else 'no injected failures')
    fig.suptitle(f'{head.split(":")[0]}: {what}, {kind} (simulated, one run per seed)', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(out_png, dpi=120)


if __name__ == '__main__':
    main()
