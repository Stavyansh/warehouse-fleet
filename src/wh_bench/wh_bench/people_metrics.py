"""Robot-to-person distances for a fleet run with people (v10; no ROS).

The gap is from the robot's outline (rectangle) to the person's body (a circle
of radius PERSON_R), both from Gazebo's true poses. An encounter is one spell
with the gap under ENCOUNTER_M; its closest approach is the smallest gap in it.
"""
import numpy as np
from shapely.geometry import Point

from .fleet_metrics import episodes, outline, resample

PERSON_R = 0.25
ENCOUNTER_M = 1.0


def person_gaps(robots, people, dt=0.1):
    """robots, people: {name: [(t, x, y, yaw), ...]}. Returns {(robot, person): gaps}."""
    t0 = max(min(p[0] for p in tr) for tr in list(robots.values()) + list(people.values()))
    t1 = min(max(p[0] for p in tr) for tr in list(robots.values()) + list(people.values()))
    grid = np.arange(t0, t1, dt)
    rp = {k: resample(v, grid) for k, v in robots.items()}
    pp = {k: resample(v, grid) for k, v in people.items()}
    out = {}
    for r, (xr, yr, tr) in rp.items():
        for p, (xp, yp, _) in pp.items():
            d = np.hypot(xr - xp, yr - yp)
            g = d - 0.43 - PERSON_R            # 0.43 = half the robot's diagonal
            for i in np.where(d < 2.0)[0]:
                if not (np.isnan(xr[i]) or np.isnan(xp[i])):
                    g[i] = outline(xr[i], yr[i], tr[i]).distance(Point(xp[i], yp[i])) - PERSON_R
            out[(r, p)] = g
    return out


def closest_approaches(gap, below=ENCOUNTER_M):
    inside = np.nan_to_num(gap, nan=np.inf) < below
    mins, cur = [], None
    for g, ins in zip(gap, inside):
        if ins:
            cur = g if cur is None else min(cur, g)
        elif cur is not None:
            mins.append(float(cur))
            cur = None
    if cur is not None:
        mins.append(float(cur))
    return mins


def summarise_people(gaps, near=0.3, contact=0.02):
    mins = [m for g in gaps.values() for m in closest_approaches(g)]
    allg = np.concatenate(list(gaps.values())) if gaps else np.array([np.nan])
    return {
        'person_min_gap_m': float(np.nanmin(allg)) if np.isfinite(allg).any() else None,
        'person_near_misses': sum(episodes(g, near) for g in gaps.values()),
        'person_contacts': sum(episodes(g, contact) for g in gaps.values()),
        'person_encounters': len(mins),
        'person_closest_median_m': float(np.median(mins)) if mins else None,
        'closest': mins,
    }
