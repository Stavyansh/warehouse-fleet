"""Fleet metrics for an order run (no ROS).

Inputs are plain data: the orders as the harness recorded them, and each
robot's true track [(t, x, y, yaw), ...]. All times are sim seconds.

An order record has release_s, and if it got that far: robot (assigned),
start_s (first seen underway), finish_s, outcome ('done', 'timeout',
'failed', 'canceled', 'killed', 'not_started').
"""
import bisect
import math
import statistics as st


def percentile(vals, q):
    """q-th percentile (0..100), linear between ranks; nan if empty."""
    if not vals:
        return float('nan')
    v = sorted(vals)
    k = (len(v) - 1) * q / 100.0
    lo = int(math.floor(k))
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def mean(vals):
    return st.mean(vals) if vals else float('nan')


def busy_intervals(orders, robot, t_end):
    """Merged [start, end] intervals in which `robot` was working on an order."""
    iv = sorted((o['start_s'], o.get('finish_s', t_end)) for o in orders
                if o.get('robot') == robot and o.get('start_s') is not None)
    merged = []
    for a, b in iv:
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def idle_share(orders, robots, t0, t1):
    """Share of robot-time in [t0, t1] not spent on any order."""
    total = (t1 - t0) * len(robots)
    if total <= 0:
        return float('nan')
    busy = sum(max(0.0, min(b, t1) - max(a, t0))
               for r in robots for a, b in busy_intervals(orders, r, t1))
    return 1.0 - busy / total


def distance(track):
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(track, track[1:]))


def stuck_episodes(orders, tracks, window_s=120.0, min_move_m=0.5):
    """Deadlock proxy: times a robot with an order underway moved less than
    `min_move_m` over `window_s`. Each such stretch counts once.
    Returns a list of (robot, t_start)."""
    out = []
    for o in orders:
        r, a = o.get('robot'), o.get('start_s')
        if r is None or a is None or r not in tracks:
            continue
        b = o.get('finish_s', a)
        tr = [p for p in tracks[r] if a <= p[0] <= b][::10]   # ~1 Hz is enough
        j, last_end = 0, -1.0
        for i, p in enumerate(tr):
            while tr[j][0] < p[0] - window_s:
                j += 1
            if p[0] - tr[j][0] < window_s * 0.95 or tr[j][0] < last_end:
                continue
            seg = tr[j:i + 1]
            if max(math.hypot(q[1] - seg[0][1], q[2] - seg[0][2]) for q in seg) < min_move_m:
                out.append((r, tr[j][0]))
                last_end = p[0]
    return out


def order_summary(orders, robots, tracks, t0, t1):
    """Headline numbers for one run; t0..t1 is the measured span (sim s)."""
    done = [o for o in orders if o['outcome'] == 'done']
    hours = (t1 - t0) / 3600.0
    return {
        'orders': len(orders),
        'done': len(done),
        'orders_per_hour': len(done) / hours if hours > 0 else float('nan'),
        'order_time_mean_s': mean([o['finish_s'] - o['release_s'] for o in done]),
        'order_time_p95_s': percentile([o['finish_s'] - o['release_s'] for o in done], 95),
        'wait_mean_s': mean([o['start_s'] - o['release_s'] for o in done
                             if o.get('start_s') is not None]),
        'idle_share': idle_share(orders, robots, t0, t1),
        'distance_m': sum(distance([p for p in tracks.get(r, []) if t0 <= p[0] <= t1])
                          for r in robots),
        'stuck_episodes': len(stuck_episodes(orders, tracks)),
    }


def lost_episodes(estimate, truth, err_m=1.0, min_s=10.0):
    """Stretches where the robot's own estimate was more than `err_m` from the
    truth for at least `min_s`. estimate, truth: [(t, x, y, yaw), ...] sorted.
    Returns [(t_start, t_end), ...]; a stretch still open at the end counts."""
    if not estimate or not truth:
        return []
    tt = [p[0] for p in truth]
    out, start, last = [], None, None
    for t, x, y, _ in estimate:
        k = bisect.bisect_left(tt, t)
        if k == len(tt):
            k -= 1
        if abs(tt[k] - t) > 1.0:
            continue
        bad = math.hypot(truth[k][1] - x, truth[k][2] - y) > err_m
        if bad and start is None:
            start = t
        if not bad and start is not None:
            if t - start >= min_s:
                out.append((start, t))
            start = None
        last = t
    if start is not None and last - start >= min_s:
        out.append((start, last))
    return out
