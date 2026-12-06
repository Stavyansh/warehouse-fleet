#!/usr/bin/env python3
"""Sample CPU and RAM of the simulator and ROS processes every few seconds.

    sample_resources.py <out.csv> [period_s]

Runs until killed (SIGINT/SIGTERM). Each row: wall time, then per group the
summed CPU (% of one core) and resident memory (MB), then system-wide used
memory (MB, total minus available). Groups:
  gz     - Gazebo server
  nav2   - Nav2 containers (one per robot)
  robot  - bridges, robot_state_publisher, controller spawners
  bench  - test nodes (nav_goals, wh_fleet bench)
  rmf    - Open-RMF schedule, dispatcher and our fleet adapter
  other  - any other process started from /opt/ros or this workspace
"""
import csv
import signal
import sys
import time

import psutil

GROUPS = ['gz', 'nav2', 'robot', 'bench', 'rmf', 'other']


def group(cmd):
    if 'gz sim' in cmd or 'gz_tools_vendor' in cmd:
        return 'gz'
    if 'component_container' in cmd:
        return 'nav2'
    if any(s in cmd for s in ('parameter_bridge', 'robot_state_publisher', 'spawner')):
        return 'robot'
    if 'nav_goals' in cmd or 'lib/wh_fleet/bench' in cmd:
        return 'bench'
    if 'rmf_' in cmd or 'lib/wh_fleet/' in cmd:
        return 'rmf'
    if '/opt/ros/' in cmd or 'warehouse-fleet/install' in cmd:
        return 'other'
    return None


def main():
    out = sys.argv[1]
    period = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    signal.signal(signal.SIGINT, lambda *_: running.__setitem__(0, False))
    procs = {}
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + [f'{g}_{k}' for g in GROUPS for k in ('cpu', 'mb')]
                   + ['sys_used_mb', 'n_procs'])
        while running[0]:
            cpu = dict.fromkeys(GROUPS, 0.0)
            mb = dict.fromkeys(GROUPS, 0.0)
            seen = set()
            for p in psutil.process_iter(['pid', 'cmdline']):
                try:
                    g = group(' '.join(p.info['cmdline'] or []))
                    if g is None:
                        continue
                    seen.add(p.pid)
                    if p.pid not in procs:          # first sample primes cpu_percent
                        procs[p.pid] = p
                        p.cpu_percent(None)
                        continue
                    cpu[g] += procs[p.pid].cpu_percent(None)
                    mb[g] += p.memory_info().rss / 2**20
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            procs = {k: v for k, v in procs.items() if k in seen}
            vm = psutil.virtual_memory()
            w.writerow([f'{time.time():.1f}']
                       + [f'{v:.1f}' for g in GROUPS for v in (cpu[g], mb[g])]
                       + [f'{(vm.total - vm.available) / 2**20:.0f}', len(seen)])
            f.flush()
            time.sleep(period)


if __name__ == '__main__':
    main()
