#!/usr/bin/env python3
"""Summarise Nav2 goal-benchmark runs: per-seed table plus mean and spread.

Usage: summarise_nav.py "<label>" data/logs/<tag>_seed*.json
"""
import json
import statistics
import sys

ROWS = [('success_rate', 'success rate', '{:.0%}'),
        ('mean_time_s', 'mean time per goal (s)', '{:.1f}'),
        ('mean_path_m', 'mean path length (m)', '{:.2f}'),
        ('path_ratio', 'path / straight line', '{:.3f}'),
        ('mean_speed_mps', 'mean speed (m/s)', '{:.3f}'),
        ('loc_err_mean_m', 'localisation error, mean (m)', '{:.3f}'),
        ('loc_err_p95_m', 'localisation error, 95th pct (m)', '{:.3f}'),
        ('loc_err_max_m', 'localisation error, max (m)', '{:.3f}'),
        ('min_clear_m', 'closest robot-to-obstacle gap (m)', '{:.3f}'),
        ('mean_min_clear_m', 'mean per-goal closest gap (m)', '{:.3f}'),
        ('ang_acc_rms', 'RMS angular accel (rad/s^2)', '{:.2f}'),
        ('turn_deg_per_m', 'turning per metre (deg/m)', '{:.1f}'),
        ('real_time_factor', 'real-time factor', '{:.2f}')]

label, paths = sys.argv[1], sorted(sys.argv[2:])
runs = [json.load(open(p)) for p in paths]
S = [r['summary'] for r in runs]
seeds = [s['seed'] for s in S]
out = [f'{label} (SIMULATED)',
       f"{len(S)} seeds x {S[0]['goals']} goals, seeded random free-space goals, "
       'headless Gazebo Harmonic',
       f"{'metric':34s}" + ''.join(f'{"seed " + str(s):>10s}' for s in seeds)
       + f"{'mean':>10s}{'min':>10s}{'max':>10s}"]
for k, name, fmt in ROWS:
    if any(k not in s for s in S):
        continue
    v = [s[k] for s in S]
    cells = [fmt.format(x) for x in v] + [fmt.format(statistics.mean(v)),
                                          fmt.format(min(v)), fmt.format(max(v))]
    out.append(f'{name:34s}' + ''.join(f'{c:>10s}' for c in cells))
fails = [(s['seed'], g['i'] + 1, g['goal'], g['status'], round(g['final_err_m'], 2))
         for s, r in zip(S, runs) for g in r['goals'] if not g['success']]
out.append('After each failed goal the robot is teleported onto that goal and AMCL re-seeded.')
out.append('failed goals (seed, #, goal, status, final error m): '
           + (', '.join(map(str, fails)) if fails else 'none'))
print('\n'.join(out))
