#!/usr/bin/env python3
"""Summarise v5 runs (Open-RMF vs plain Nav2 on the same scenario).

    summarise_v5.py <label> <run.json> [run.json ...]

Per run: tasks done, time per task, robot-robot contacts and near misses,
time spent stopped while a task was open (waiting), and true path length.
Per head-on round (2 robots): did both get through, any contact, how long.
"""
import csv
import json
import math
import statistics as st
import sys

import numpy as np

sys.path.insert(0, 'src/wh_bench')
from wh_bench.fleet_metrics import episodes, pair_gaps  # noqa: E402

NEAR, CONTACT = 0.3, 0.02


def load_tracks(path):
    tr = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            tr.setdefault(r['robot'], []).append(
                (float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    return tr


def window(track, t0, t1):
    return [p for p in track if t0 <= p[0] <= t1]


def path_len(track):
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(track, track[1:]))


def stopped_s(track, v=0.05):
    s = 0.0
    for a, b in zip(track, track[1:]):
        dt = b[0] - a[0]
        if 0 < dt < 1.0 and math.hypot(b[1] - a[1], b[2] - a[2]) / dt < v:
            s += dt
    return s


def run_summary(path):
    d = json.load(open(path))
    tracks = load_tracks(path[:-5] + '_tracks.csv')
    grid, gaps = pair_gaps(tracks) if len(tracks) > 1 else (np.array([]), {})
    tasks = d['tasks']
    for t in tasks:
        w = window(tracks[t['robot']], t['release_s'], t['finish_s'])
        t['path_m'] = path_len(w)
        t['stopped_s'] = stopped_s(w)
        t['time_s'] = t['finish_s'] - t['release_s']
    rounds = []
    for rd in d['rounds']:
        m = (grid >= rd['start_s']) & (grid <= rd['end_s'])
        rt = sorted((t for t in tasks if t['round'] == rd['round']),
                    key=lambda t: (int(t['robot'][5:]), t['release_s']))
        rounds.append({
            'round': rd['round'], 'time_s': rd['end_s'] - rd['start_s'],
            'all_done': all(t['outcome'] == 'done' for t in rt),
            'contacts': sum(episodes(g[m], CONTACT) for g in gaps.values()),
            'min_gap_m': float(np.nanmin([np.nanmin(g[m]) for g in gaps.values()]))
            if gaps and m.any() else float('nan'),
            'paths_m': [round(t['path_m'], 1) for t in rt],
            'stopped_s': [round(t['stopped_s'], 1) for t in rt]})
    done = [t for t in tasks if t['outcome'] == 'done']
    allg = np.concatenate(list(gaps.values())) if gaps else np.array([np.nan])
    return {
        'mode': d['mode'], 'robots': len(d['robots']), 'tasks': len(tasks),
        'done': len(done), 'outcomes': {o: sum(t['outcome'] == o for t in tasks)
                                        for o in sorted({t['outcome'] for t in tasks})},
        'time_per_task_s': st.mean(t['time_s'] for t in done) if done else float('nan'),
        'stopped_per_task_s': st.mean(t['stopped_s'] for t in done) if done else float('nan'),
        'path_per_task_m': st.mean(t['path_m'] for t in done) if done else float('nan'),
        'contacts': sum(episodes(g, CONTACT) for g in gaps.values()),
        'near_misses': sum(episodes(g, NEAR) for g in gaps.values()),
        'min_robot_gap_m': float(np.nanmin(allg)) if np.isfinite(allg).any() else float('nan'),
        'sim_s': d['sim_s'], 'real_time_factor': d['real_time_factor'], 'rounds': rounds}


def main():
    label, paths = sys.argv[1], sys.argv[2:]
    runs = [run_summary(p) for p in paths]
    print(f'{label} (SIMULATED)')
    for p, r in zip(paths, runs):
        print(f"{p}: {r['mode']} N={r['robots']}: {r['done']}/{r['tasks']} tasks done "
              f"{r['outcomes']}, {r['time_per_task_s']:.1f} s/task "
              f"(stopped {r['stopped_per_task_s']:.1f} s), {r['path_per_task_m']:.1f} m/task, "
              f"contacts {r['contacts']}, near misses {r['near_misses']}, "
              f"min gap {r['min_robot_gap_m']:.2f} m, RTF {r['real_time_factor']:.2f}")
        if r['robots'] == 2:
            for rd in r['rounds']:
                print(f"   round {rd['round'] + 1}: {'ok  ' if rd['all_done'] else 'FAIL'} "
                      f"{rd['time_s']:6.1f} s, contacts {rd['contacts']}, "
                      f"min gap {rd['min_gap_m']:.2f} m, paths r1,r2 {rd['paths_m']} m, "
                      f"stopped r1,r2 {rd['stopped_s']} s")


if __name__ == '__main__':
    main()
