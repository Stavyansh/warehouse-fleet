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
    out = {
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
    if all('min_clear_m' in g for g in goals):
        clear = [g['min_clear_m'] for g in ok if math.isfinite(g['min_clear_m'])]
        out.update({
            'min_clear_m': min(clear) if clear else float('nan'),
            'mean_min_clear_m': float(np.mean(clear)) if clear else float('nan'),
            'ang_acc_rms': float(np.nanmean([g['ang_acc_rms'] for g in ok])) if ok else float('nan'),
            'turn_deg_per_m': float(np.nanmean([g['turn_deg_per_m'] for g in ok])) if ok else float('nan'),
        })
    return out


# Robot outline (base_footprint frame): half length and half width, metres.
HALF_L, HALF_W = 0.32, 0.28


def footprint_points(pose, half_l=HALF_L, half_w=HALF_W, step=0.05):
    """Points every `step` metres along the robot's rectangular outline."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    corners = [(half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w)]
    pts = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for k in range(n):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            pts.append((x + c * px - s * py, y + s * px + c * py))
    return pts


def min_footprint_clearance(layout, track, every=5):
    """Smallest gap between the robot outline and any obstacle along a track."""
    best = math.inf
    for t, x, y, th in track[::every]:
        if layout.clearance(x, y) > 1.5:   # centre far from everything: skip
            continue
        best = min(best, min(layout.clearance(px, py) for px, py in footprint_points((x, y, th))))
    return best


def smoothness(track, window=5):
    """(RMS angular acceleration rad/s^2, degrees turned per metre driven).

    Yaw rate is the time derivative of heading, averaged over `window` samples
    (0.1 s at 50 Hz) to remove sampling noise before differentiating again.
    """
    if len(track) < window + 3:
        return float('nan'), float('nan')
    tr = np.asarray(track, dtype=float)
    t, yaw = tr[:, 0], np.unwrap(tr[:, 3])
    dt = np.diff(t)
    keep = dt > 1e-6
    w = np.diff(yaw)[keep] / dt[keep]
    tm = (t[1:][keep] + t[:-1][keep]) / 2
    kernel = np.ones(window) / window
    w = np.convolve(w, kernel, mode='valid')
    tm = np.convolve(tm, kernel, mode='valid')
    a = np.diff(w) / np.diff(tm)
    dist = path_length(track)
    turn = math.degrees(float(np.abs(np.diff(yaw)).sum()))
    return float(np.sqrt(np.mean(a ** 2))), (turn / dist if dist > 0.5 else float('nan'))
