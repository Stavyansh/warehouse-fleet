#!/usr/bin/env python3
"""Summarise v1 odometry-loop runs: mean and spread of each metric."""
import json
import statistics
import sys

KEYS = [('distance_m', 'distance driven (m)', 1),
        ('final_pos_err_m', 'final position error (m)', 3),
        ('final_yaw_err_deg', 'final heading error (deg)', 2),
        ('max_pos_err_m', 'max position error (m)', 3),
        ('rms_pos_err_m', 'RMS position error (m)', 3),
        ('drift_pct', 'drift (% of distance)', 2),
        ('real_time_factor', 'real-time factor', 2)]

label = sys.argv[1]
runs = [json.load(open(p)) for p in sys.argv[2:]]
r0 = runs[0]
print(f'v1: wheel odometry vs Gazebo truth (SIMULATED), {label}')
print(f"loop: 10 m x 3 m rectangle, {r0['laps']} laps, {r0['speed']} m/s max, "
      f'{len(runs)} runs, headless Gazebo Harmonic')
print(f"{'metric':32s} {'mean':>9s} {'min':>9s} {'max':>9s}")
for k, label, d in KEYS:
    v = [r[k] for r in runs]
    print(f'{label:32s} {statistics.mean(v):9.{d}f} {min(v):9.{d}f} {max(v):9.{d}f}')
