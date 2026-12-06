"""Robot-to-robot distances for a fleet run (no ROS).

Each robot's true track is a list of (t, x, y, yaw) on the shared sim clock.
Tracks are resampled onto one time grid; at each instant the gap between every
pair of robot outlines (rectangles) is measured.
"""
import itertools
import math

import numpy as np
from shapely.geometry import Polygon

from .nav_metrics import HALF_L, HALF_W


def outline(x, y, yaw, half_l=HALF_L, half_w=HALF_W):
    c, s = math.cos(yaw), math.sin(yaw)
    return Polygon([(x + c * a - s * b, y + s * a + c * b)
                    for a, b in ((half_l, half_w), (half_l, -half_w),
                                 (-half_l, -half_w), (-half_l, half_w))])


def resample(track, grid, max_gap=0.5):
    """(x, y, yaw) arrays on `grid`; NaN where the track has no sample within
    max_gap seconds (outside the run, or across a teleport)."""
    tr = np.asarray(track, dtype=float)
    t = tr[:, 0]
    out = [np.interp(grid, t, tr[:, i]) for i in (1, 2)]
    out.append(np.interp(grid, t, np.unwrap(tr[:, 3])))
    idx = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    near = np.minimum(np.abs(grid - t[idx - 1]), np.abs(t[idx] - grid))
    gap = (t[idx] - t[idx - 1]) > max_gap
    bad = (grid < t[0]) | (grid > t[-1]) | (gap & (near > 0.05))
    for a in out:
        a[bad] = np.nan
    return out


def pair_gaps(tracks, dt=0.1):
    """tracks: {name: [(t, x, y, yaw), ...]}. Returns (grid, {(a, b): gap array})."""
    t0 = max(min(p[0] for p in tr) for tr in tracks.values())
    t1 = min(max(p[0] for p in tr) for tr in tracks.values())
    grid = np.arange(t0, t1, dt)
    pos = {k: resample(v, grid) for k, v in tracks.items()}
    gaps = {}
    for a, b in itertools.combinations(sorted(tracks), 2):
        g = np.full(len(grid), np.nan)
        (xa, ya, ta), (xb, yb, tb) = pos[a], pos[b]
        for i in range(len(grid)):
            if np.isnan(xa[i]) or np.isnan(xb[i]):
                continue
            # Far apart: no need for the polygon distance.
            d = math.hypot(xa[i] - xb[i], ya[i] - yb[i])
            g[i] = d - 2 * math.hypot(HALF_L, HALF_W) if d > 2.0 else \
                outline(xa[i], ya[i], ta[i]).distance(outline(xb[i], yb[i], tb[i]))
        gaps[(a, b)] = g
    return grid, gaps


def episodes(gap, below):
    """Number of separate spells where gap < below (NaN ends a spell)."""
    inside = np.nan_to_num(gap, nan=np.inf) < below
    return int(np.sum(inside[1:] & ~inside[:-1]) + (1 if len(inside) and inside[0] else 0))


def summarise_gaps(gaps, near=0.3, contact=0.02):
    allg = np.concatenate(list(gaps.values())) if gaps else np.array([np.nan])
    return {
        'min_robot_gap_m': float(np.nanmin(allg)) if np.isfinite(allg).any() else float('nan'),
        'near_misses': sum(episodes(g, near) for g in gaps.values()),
        'contacts': sum(episodes(g, contact) for g in gaps.values()),
        'near_m': near, 'contact_m': contact,
    }
