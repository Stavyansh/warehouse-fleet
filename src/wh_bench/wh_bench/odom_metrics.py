"""Odometry error against simulator truth (no ROS).

odom samples: (t, x, y, yaw) in the odom frame, which starts at the spawn pose.
truth samples: (t, x, y, yaw) in the world frame.
The odom track is moved into the world frame using the first truth pose, then
compared with truth interpolated at the odom timestamps.
"""
import math

import numpy as np

from .geometry import compose, wrap


def to_world(odom, start):
    return [(t, *compose(start, (x, y, th))) for t, x, y, th in odom]


def interp_truth(truth, times):
    tr = np.asarray(truth, dtype=float)
    yaw = np.unwrap(tr[:, 3])
    return np.stack([np.interp(times, tr[:, 0], tr[:, i]) for i in (1, 2)]
                    + [np.interp(times, tr[:, 0], yaw)], axis=1)


def odom_errors(odom, truth):
    """Per-sample errors and summary. Returns dict."""
    if len(odom) < 2 or len(truth) < 2:
        raise ValueError('need at least two samples of each')
    start = tuple(truth[0][1:])
    od = np.asarray(to_world(odom, start), dtype=float)
    t0, t1 = truth[0][0], truth[-1][0]
    od = od[(od[:, 0] >= t0) & (od[:, 0] <= t1)]
    tr = interp_truth(truth, od[:, 0])
    pos_err = np.hypot(od[:, 1] - tr[:, 0], od[:, 2] - tr[:, 1])
    yaw_err = np.array([wrap(a - b) for a, b in zip(od[:, 3], tr[:, 2])])
    steps = np.hypot(np.diff(tr[:, 0]), np.diff(tr[:, 1]))
    dist = float(steps.sum())
    final = float(pos_err[-1])
    return {
        'samples': int(len(od)),
        'distance_m': dist,
        'final_pos_err_m': final,
        'final_yaw_err_deg': math.degrees(abs(float(yaw_err[-1]))),
        'max_pos_err_m': float(pos_err.max()),
        'rms_pos_err_m': float(np.sqrt(np.mean(pos_err ** 2))),
        'max_yaw_err_deg': math.degrees(float(np.abs(yaw_err).max())),
        'drift_pct': 100.0 * final / dist if dist > 0 else float('nan'),
        'pos_err': pos_err,
        'yaw_err': yaw_err,
    }
