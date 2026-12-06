"""Per-goal and per-run navigation metrics (no ROS)."""
import math

import numpy as np

from .geometry import wrap


def path_length(track):
    """Length of an (t, x, y, ...) track."""
    return float(sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(track, track[1:])))


def loc_errors(est, truth):
    """Position and heading error of estimate samples vs truth interpolated in time.

    est, truth: lists of (t, x, y, yaw), both in the world frame.
    Returns two numpy arrays (metres, radians); samples outside truth's time span
    are dropped.
    """
    if len(est) == 0 or len(truth) < 2:
        return np.array([]), np.array([])
    tr = np.asarray(truth, dtype=float)
    es = np.asarray(est, dtype=float)
    es = es[(es[:, 0] >= tr[0, 0]) & (es[:, 0] <= tr[-1, 0])]
    if len(es) == 0:
        return np.array([]), np.array([])
    tx = np.interp(es[:, 0], tr[:, 0], tr[:, 1])
    ty = np.interp(es[:, 0], tr[:, 0], tr[:, 2])
    tyaw = np.interp(es[:, 0], tr[:, 0], np.unwrap(tr[:, 3]))
    pos = np.hypot(es[:, 1] - tx, es[:, 2] - ty)
    yaw = np.array([abs(wrap(a - b)) for a, b in zip(es[:, 3], tyaw)])
    return pos, yaw


def summarise(goals):
    """goals: list of dicts with success, time_s, path_m, straight_m, loc_pos (array)."""
    ok = [g for g in goals if g['success']]
    allpos = np.concatenate([g['loc_pos'] for g in goals if len(g['loc_pos'])]) \
        if any(len(g['loc_pos']) for g in goals) else np.array([np.nan])
    return {
        'goals': len(goals),
        'succeeded': len(ok),
        'success_rate': len(ok) / len(goals) if goals else float('nan'),
        'mean_time_s': float(np.mean([g['time_s'] for g in ok])) if ok else float('nan'),
        'mean_path_m': float(np.mean([g['path_m'] for g in ok])) if ok else float('nan'),
        'path_ratio': float(np.mean([g['path_m'] / g['straight_m'] for g in ok
                                     if g['straight_m'] > 0])) if ok else float('nan'),
        'mean_speed_mps': float(sum(g['path_m'] for g in ok) / sum(g['time_s'] for g in ok))
        if ok else float('nan'),
        'loc_err_mean_m': float(np.nanmean(allpos)),
        'loc_err_p95_m': float(np.nanpercentile(allpos, 95)),
        'loc_err_max_m': float(np.nanmax(allpos)),
    }
