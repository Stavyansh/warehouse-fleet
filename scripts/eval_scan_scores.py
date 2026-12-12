#!/usr/bin/env python3
"""Offline check of the monitor's scan-fit scores on recorded scans (v10).

Usage: eval_scan_scores.py <bag dir> [<map yaml>]

For every recorded scan, the robot's true pose (Gazebo, scoring only) is
looked up and each score is computed there (should be high: the robot is not
lost) and at wrong poses: 1.0 m and 2.0 m off in a seeded random direction,
45 deg off, and a far "kidnap" pose 5-15 m away (should be low). SIMULATED.
"""
import math
import os
import random
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'wh_fleet'))
from wh_fleet.relocalise import MapMatcher  # noqa: E402

LIDAR_X = 0.15


def read(bag):
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id=''), ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    scans, truth = {}, {}
    while r.has_next():
        topic, data, _ = r.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        robot = topic.split('/')[1]
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic.endswith('/scan'):
            scans.setdefault(robot, []).append((st, msg))
        elif topic.endswith('/ground_truth'):
            p = msg.pose.pose
            yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                             1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
            truth.setdefault(robot, []).append((st, p.position.x, p.position.y, yaw))
    return scans, truth


def main():
    bag = sys.argv[1]
    mp = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
        os.path.dirname(__file__), '..', 'src', 'wh_nav', 'maps', 'warehouse.yaml')
    M = MapMatcher.from_yaml(mp)
    scans, truth = read(bag)
    rng = random.Random(1)
    variants = {
        'old score (v8)': lambda p, b: M.score(p, b),
        'seen, any wall touch': lambda p, b: M.score_seen(p, b, clear_after=-1.0),
        'seen, crossed (0.2 m)': lambda p, b: M.score_seen(p, b, clear_after=0.2),
        'seen, crossed (0.3 m)': lambda p, b: M.score_seen(p, b, clear_after=0.3),
    }
    cases = ['truth', '1 m off', '2 m off', '45 deg off', 'kidnap 5-15 m']
    res = {v: {c: [] for c in cases} for v in variants}
    n = 0
    for robot, sc in scans.items():
        tr = truth.get(robot)
        if not tr:
            continue
        ts = np.array([q[0] for q in tr])
        for st, msg in sc[::10]:                      # every 10th scan (1 s)
            i = int(np.argmin(np.abs(ts - st)))
            if abs(ts[i] - st) > 0.1:
                continue
            _, x, y, yaw = tr[i]
            b = MapMatcher.beams(msg.ranges, msg.angle_min, msg.angle_increment, LIDAR_X,
                                 msg.range_max)
            a = rng.uniform(-math.pi, math.pi)
            d = rng.uniform(5, 15)
            poses = {'truth': (x, y, yaw),
                     '1 m off': (x + math.cos(a), y + math.sin(a), yaw),
                     '2 m off': (x + 2 * math.cos(a), y + 2 * math.sin(a), yaw),
                     '45 deg off': (x, y, yaw + math.radians(45)),
                     'kidnap 5-15 m': (x + d * math.cos(a), y + d * math.sin(a),
                                       rng.uniform(-math.pi, math.pi))}
            for v, f in variants.items():
                for c, p in poses.items():
                    res[v][c].append(f(p, b))
            n += 1
    print(f'{n} scans from {len(scans)} robots (SIMULATED). Per case: '
          'median score, share < 0.5 (lost alarm side), share with no verdict')
    print('variant'.ljust(24) + ''.join(c.rjust(24) for c in cases))
    for v in variants:
        row = v.ljust(24)
        for c in cases:
            vals = res[v][c]
            num = np.array([x for x in vals if x is not None])
            none = 1 - len(num) / len(vals)
            row += (f'{np.median(num):.2f} {np.mean(num < 0.5):.2f} {none:.2f}'
                    if len(num) else 'n/a').rjust(24)
        print(row)


if __name__ == '__main__':
    main()
