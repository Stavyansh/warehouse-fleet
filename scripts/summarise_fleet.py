#!/usr/bin/env python3
"""Summarise one fleet run: goals per robot, robot-to-robot gaps, CPU and RAM.

    summarise_fleet.py <run prefix> <N robots>

Reads <prefix>_robot<k>.json / _tracks.csv and <prefix>_res.csv, writes
<prefix>.json and prints a short text summary.
"""
import csv
import json
import sys

import numpy as np

sys.path.insert(0, 'src/wh_bench')
from wh_bench.fleet_metrics import pair_gaps, summarise_gaps  # noqa: E402


def tracks(path):
    with open(path) as f:
        return [(float(r['t']), float(r['x']), float(r['y']), float(r['yaw']))
                for r in csv.DictReader(f)]


def resources(path):
    """Idle baseline = rows before any ROS process; busy = rows while the test
    nodes run and every Nav2 container is up."""
    with open(path) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    idle = [r for r in rows if r['n_procs'] == 0] or rows[:1]
    busy = [r for r in rows if r['bench_mb'] > 0 and r['nav2_mb'] > 0]
    peak_nav2 = max(r['nav2_mb'] for r in busy)
    busy = [r for r in busy if r['nav2_mb'] > 0.8 * peak_nav2]

    def mean(k):
        return float(np.mean([r[k] for r in busy]))
    groups = ('gz', 'nav2', 'robot', 'bench', 'other')
    return {
        'cpu_gz': mean('gz_cpu'), 'cpu_nav2': mean('nav2_cpu'),
        'cpu_ros_total': sum(mean(f'{g}_cpu') for g in groups),
        'mb_gz': mean('gz_mb'), 'mb_nav2': mean('nav2_mb'),
        'mb_ros_total': sum(mean(f'{g}_mb') for g in groups),
        'sys_used_delta_mb': mean('sys_used_mb') - float(np.mean([r['sys_used_mb'] for r in idle])),
        'samples': len(busy),
    }


def main():
    prefix, n = sys.argv[1], int(sys.argv[2])
    runs = {f'robot{k}': json.load(open(f'{prefix}_robot{k}.json')) for k in range(1, n + 1)}
    goals = [g for r in runs.values() for g in r['goals']]
    ok = [g for g in goals if g['success']]
    res = resources(f'{prefix}_res.csv')
    gaps = summarise_gaps(pair_gaps({k: tracks(f'{prefix}_robot{k[5:]}_tracks.csv')
                                     for k in runs})[1]) if n > 1 else {}
    s = {
        'robots': n, 'goals': len(goals), 'succeeded': len(ok),
        'success_rate': len(ok) / len(goals),
        'per_robot_success': {k: r['summary']['succeeded'] for k, r in runs.items()},
        'mean_time_s': float(np.mean([g['time_s'] for g in ok])),
        'mean_speed_mps': sum(g['path_m'] for g in ok) / sum(g['time_s'] for g in ok),
        'loc_err_mean_m': float(np.mean([r['summary']['loc_err_mean_m'] for r in runs.values()])),
        'loc_err_max_m': max(r['summary']['loc_err_max_m'] for r in runs.values()),
        'real_time_factor': float(np.mean([r['summary']['real_time_factor']
                                           for r in runs.values()])),
        **gaps, **res,
        'failed': [(k, g['i'] + 1, [round(v, 1) for v in g['goal'][:2]], g['status'],
                    round(g['final_err_m'], 2))
                   for k, r in runs.items() for g in r['goals'] if not g['success']],
    }
    json.dump(s, open(f'{prefix}.json', 'w'), indent=1)
    print(f"N={n}: {len(ok)}/{len(goals)} goals ({s['success_rate']:.0%}), "
          f"{s['mean_time_s']:.1f} s/goal, RTF {s['real_time_factor']:.2f}, "
          f"loc err mean {s['loc_err_mean_m']:.2f} max {s['loc_err_max_m']:.2f} m")
    if n > 1:
        print(f"  robot gaps: min {s['min_robot_gap_m']:.2f} m, near misses (<{s['near_m']} m) "
              f"{s['near_misses']}, contacts {s['contacts']}")
    print(f"  CPU (% of one core): gz {s['cpu_gz']:.0f}, Nav2 {s['cpu_nav2']:.0f}, "
          f"all {s['cpu_ros_total']:.0f}; RAM MB: gz {s['mb_gz']:.0f}, Nav2 {s['mb_nav2']:.0f}, "
          f"all {s['mb_ros_total']:.0f}, system +{s['sys_used_delta_mb']:.0f}")
    print(f"  failed: {s['failed'] or 'none'}")


if __name__ == '__main__':
    main()
