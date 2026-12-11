#!/usr/bin/env python3
"""v10 summary: the same fleet with 0, 5 and 10 people walking in the rack area.

Usage: summarise_v10.py <out.txt> <out.png> "<heading>" <prefix>=<label> [<prefix>=<label> ...]
Runs are data/logs/<prefix>_s<seed>_orders_n6_rep1.* ; people tracks come from
<run>_people.csv (Gazebo truth, scoring only). Everything is SIMULATED.
"""
import csv
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'wh_bench'))
from summarise_v5 import load_tracks  # noqa: E402
from summarise_v8 import load, mean_of  # noqa: E402
from wh_bench.people_metrics import person_gaps, summarise_people  # noqa: E402


def people_tracks(path):
    tr = {}
    if not os.path.exists(path):
        return tr
    with open(path) as f:
        for r in csv.DictReader(f):
            tr.setdefault(r['person'], []).append(
                (float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    return tr


def people_stats(base):
    pt = people_tracks(base + '_people.csv')
    if not pt:
        return {'person_near_misses': 0, 'person_contacts': 0, 'person_encounters': 0,
                'person_min_gap_m': None, 'person_closest_median_m': None, 'closest': [],
                'yields': 0, 'give_ups': 0}
    s = summarise_people(person_gaps(load_tracks(base + '_tracks.csv'), pt))
    j = base + '_people.json'
    if os.path.exists(j):
        ppl = json.load(open(j))['people'].values()
        s['yields'] = sum(p['yields'] for p in ppl)
        s['give_ups'] = sum(p['give_ups'] for p in ppl)
    else:
        s['yields'] = s['give_ups'] = None
    return s


ROWS = [('done', 'orders done', '{:.1f}'),
        ('orders_per_hour', 'orders per hour', '{:.1f}'),
        ('order_time_mean_s', 'order time, mean (s)', '{:.0f}'),
        ('stuck_episodes', 'stuck >120 s on an order', '{:.1f}'),
        ('lost', 'robot lost (AMCL >1 m off >=10 s)', '{:.1f}'),
        ('contacts', 'robot-robot contacts', '{:.1f}'),
        ('near_misses', 'robot-robot near misses (<0.3 m)', '{:.1f}'),
        ('person_encounters', 'robot-person encounters (<1 m)', '{:.1f}'),
        ('person_closest_median_m', 'closest approach, median (m)', '{:.2f}'),
        ('person_min_gap_m', 'closest approach, smallest (m)', '{:.2f}'),
        ('person_near_misses', 'robot-person near misses (<0.3 m)', '{:.1f}'),
        ('person_contacts', 'robot-person contacts', '{:.1f}'),
        ('yields', 'people stopping for a robot', '{:.1f}'),
        ('give_ups', 'people turning back after 8 s', '{:.1f}')]


def main():
    out_txt, out_png, heading = sys.argv[1:4]
    sets = [a.split('=', 1) for a in sys.argv[4:]]
    res = {}
    for prefix, label in sets:
        runs = load(prefix)
        for seed, s in runs.items():
            s.update(people_stats(f'data/logs/{prefix}_s{seed}_orders_n6_rep1'))
        res[label] = runs
    labels = [lab for _, lab in sets]
    seeds = sorted(set().union(*[set(r) for r in res.values()]))
    lines = [f'{heading} (SIMULATED, headless)', '', 'Orders done per seed:']
    for lab in labels:
        lines.append(f'  {lab:<12}' + '  '.join(
            f's{s} {res[lab][s]["done"]}/{res[lab][s]["orders"]}' if s in res[lab] else f's{s} -'
            for s in seeds))
    lines += ['', 'mean [min-max] over seeds'.ljust(40) + ''.join(f'{lab:>20}' for lab in labels)]
    for key, name, f in ROWS:
        row = name.ljust(40)
        for lab in labels:
            vals = [res[lab][s].get(key) for s in seeds if s in res[lab]]
            vals = [v for v in vals if v is not None]
            row += (f'{f.format(mean_of(vals))} [{f.format(min(vals))}-{f.format(max(vals))}]'
                    if vals else 'n/a').rjust(20)
        lines.append(row)
    lines += ['', 'An encounter is one spell with a robot within 1 m of a person (outline to body);',
              'its closest approach is the smallest gap in it. Truth poses, scoring only.']
    open(out_txt, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
    w = 0.8 / len(labels)
    for i, lab in enumerate(labels):
        xs = np.arange(len(seeds)) + i * w
        ax[0].bar(xs, [res[lab].get(s, {}).get('done', 0) for s in seeds], w, label=lab)
        ax[1].bar(xs, [res[lab].get(s, {}).get('person_near_misses', 0) for s in seeds], w, label=lab)
    for a, t in ((ax[0], 'orders done'), (ax[1], 'robot-person near misses (<0.3 m)')):
        a.set_xticks(np.arange(len(seeds)) + 0.4 - w / 2, [f'seed {s}' for s in seeds])
        a.set_title(t)
    ax[0].legend(fontsize=8)
    data = [[m for s in seeds if s in res[lab] for m in res[lab][s]['closest']] for lab in labels]
    keep = [(lab, d) for lab, d in zip(labels, data) if d]
    if keep:
        ax[2].hist([d for _, d in keep], bins=np.arange(0, 1.05, 0.05), label=[lab for lab, _ in keep])
        ax[2].legend(fontsize=8)
    ax[2].set_title('closest approach per encounter (m)')
    fig.suptitle(heading + ' (simulated)')
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)


if __name__ == '__main__':
    main()
