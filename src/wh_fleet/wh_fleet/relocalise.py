"""Localisation check and re-localisation by scan matching (no ROS).

AMCL can lose track of where a robot is: in v6 a robot that turned round
next to another robot at the narrow passage ended up with its heading
flipped, then drove the wrong way while its estimate drifted into a wall.

This module answers two questions with the lidar scan and the saved map:

  score(pose, scan)      how well does the scan fit the map if the robot is
                         at `pose`? = share of beam end points that land
                         within 0.25 m of a mapped wall or rack.
  search(pose, scan, r)  which pose within r metres (any heading) fits best?

If some other pose fits clearly better than the current estimate, the robot
is lost and that pose is where to re-seed AMCL. Other robots in the scan
lower the score of every candidate equally, so they do not create a false
"better" pose; that is why the test is "clearly better", not "score low".

The search is brute force over a grid (a correlative scan matcher): coarse
grid first, then a fine one around the best coarse pose.
"""
import math

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

HIT_M = 0.25          # a beam end point this close to a mapped obstacle counts as a fit
RAY_STEP_M = 0.05     # sampling step along a beam (score_seen)
MIN_JUDGED = 20       # score_seen gives no verdict on fewer judged beams
CLEAR_AFTER_M = 0.2   # score_seen: after touching a wall, a beam this far from any wall crossed it


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    fields, i = [], 0
    while len(fields) < 4:                       # magic, width, height, maxval
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            i = data.index(b'\n', i)
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        fields.append(data[i:j])
        i = j
    w, h = int(fields[1]), int(fields[2])
    img = np.frombuffer(data, np.uint8, w * h, i + 1).reshape(h, w)
    return img


class MapMatcher:
    def __init__(self, occupied, resolution, origin):
        """occupied: bool grid, row 0 = lowest y. origin: (x, y) of cell (0, 0)."""
        self.res = resolution
        self.ox, self.oy = origin
        self.h, self.w = occupied.shape
        self.dist = distance_transform_edt(~occupied) * resolution   # m to nearest obstacle

    @classmethod
    def from_yaml(cls, path):
        meta = yaml.safe_load(open(path))
        img = read_pgm(path.rsplit('/', 1)[0] + '/' + meta['image']).astype(float)
        p = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
        occupied = np.flipud(p > meta['occupied_thresh'])
        return cls(occupied, meta['resolution'], meta['origin'][:2])

    def clearance(self, x, y):
        """Distance (m) from (x, y) to the nearest mapped obstacle; 0 off the map."""
        i = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        j = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        ok = (i >= 0) & (i < self.h) & (j >= 0) & (j < self.w)
        out = np.zeros(np.shape(i))
        out[ok] = self.dist[i[ok], j[ok]]
        return out

    def _hits(self, px, py, ex, ey):
        """ex, ey: end points relative to (px, py), any matching shape."""
        x, y = px + ex, py + ey
        i = np.floor((y - self.oy) / self.res).astype(int)
        j = np.floor((x - self.ox) / self.res).astype(int)
        ok = (i >= 0) & (i < self.h) & (j >= 0) & (j < self.w)
        d = np.full(x.shape, np.inf)
        d[ok] = self.dist[i[ok], j[ok]]
        return d < HIT_M

    @staticmethod
    def beams(ranges, angle_min, angle_inc, lidar_x, max_range, keep=90):
        """Valid beams as (range, angle in robot frame), thinned to about `keep`."""
        r = np.asarray(ranges, float)
        a = angle_min + angle_inc * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < max_range - 0.05)
        r, a = r[ok], a[ok]
        step = max(1, len(r) // keep)
        return r[::step], a[::step], lidar_x

    def score(self, pose, beams):
        r, a, lx = beams
        if len(r) == 0:
            return 0.0
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        px, py = x + lx * c, y + lx * s                # lidar position
        ex, ey = r * np.cos(th + a), r * np.sin(th + a)
        return float(self._hits(px, py, ex, ey).mean())

    def score_seen(self, pose, beams, clear_after=CLEAR_AFTER_M):
        """Scan fit that ignores what is not on the map (v10).

        A beam whose end point lies on a mapped obstacle fits. A beam that
        passes through a mapped obstacle before its end point cannot be right
        from this pose: a misfit. A beam that ends in free space short of the
        next mapped obstacle hit something unmapped (a person, another robot):
        it says nothing about the pose and is left out. Returns
        fits / (fits + misfits), or None if fewer than MIN_JUDGED beams are
        judged (the robot sees mostly unmapped things).
        """
        r, a, lx = beams
        if len(r) == 0:
            return None
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        px, py = x + lx * c, y + lx * s
        ux, uy = np.cos(th + a), np.sin(th + a)
        fit = self._hits(px, py, r * ux, r * uy)
        # Samples along each beam, up to HIT_M short of its end point.
        steps = np.arange(RAY_STEP_M, r.max(), RAY_STEP_M)
        d = steps[None, :]
        inside = d < (r[:, None] - HIT_M)
        sx, sy = px + d * ux[:, None], py + d * uy[:, None]
        # Crossed a wall: touched a mapped obstacle, then got `clear_after` away
        # from every obstacle, still short of the end point. A beam that only
        # skims along a rack face stays close to it and does not count.
        clear = self.clearance(sx, sy)
        touched = np.maximum.accumulate((clear < self.res) & inside, axis=1)
        through = (touched & (clear >= clear_after) & inside).any(axis=1)
        fit &= ~through
        judged = int(fit.sum() + through.sum())
        if judged < MIN_JUDGED:
            return None
        return float(fit.sum() / judged)

    def search(self, pose, beams, radius, step=0.2, yaw_step=math.radians(10),
               min_clear=0.3, tie=0.03):
        """Best (pose, score) within `radius` m of pose, any heading.

        Long corridors and rows of identical chargers make several poses fit
        almost equally well. Among the coarse candidates within `tie` of the
        best score, the one needing the least change from `pose` wins (1 rad
        of heading counts like 1 m), then a fine search refines it.
        """
        r, a, lx = beams
        if len(r) == 0:
            return pose, 0.0
        x0, y0, th0 = pose
        g = np.arange(-radius, radius + 1e-9, step)
        gx, gy = np.meshgrid(x0 + g, y0 + g)
        gx, gy = gx.ravel(), gy.ravel()
        keep = (np.hypot(gx - x0, gy - y0) <= radius) & (self.clearance(gx, gy) >= min_clear)
        gx, gy = gx[keep], gy[keep]
        if len(gx) == 0:
            return pose, -1.0
        yaws = np.arange(-math.pi, math.pi, yaw_step)
        sc = np.stack([self._scores(gx, gy, th, r, a, lx) for th in yaws])   # (yaw, xy)
        near = np.argwhere(sc >= sc.max() - tie)
        dyaw = np.abs(np.arctan2(np.sin(yaws[near[:, 0]] - th0), np.cos(yaws[near[:, 0]] - th0)))
        cost = np.hypot(gx[near[:, 1]] - x0, gy[near[:, 1]] - y0) + dyaw
        k_yaw, k_xy = near[int(np.argmin(cost))]
        bx, by, bth = gx[k_xy], gy[k_xy], yaws[k_yaw]
        # fine search around the chosen coarse pose
        f = np.arange(-step, step + 1e-9, step / 4)
        fx, fy = np.meshgrid(bx + f, by + f)
        fx, fy = fx.ravel(), fy.ravel()
        ok = self.clearance(fx, fy) >= min_clear
        fx, fy = fx[ok], fy[ok]
        best = ((bx, by, bth), float(sc[k_yaw, k_xy]))
        d = yaw_step_deg(yaw_step)
        for th in bth + np.radians(np.arange(-d, d + 1, 2)):
            if len(fx) == 0:
                break
            fs = self._scores(fx, fy, th, r, a, lx)
            k = int(np.argmax(fs))
            if fs[k] > best[1]:
                best = ((fx[k], fy[k], th), float(fs[k]))
        (bx, by, bth), s = best
        return (float(bx), float(by), math.atan2(math.sin(bth), math.cos(bth))), s

    def global_search(self, beams, step=0.25, yaw_step=math.radians(5), min_clear=0.35,
                      apart_m=1.5):
        """Whole-map search for a robot that is lost beyond any local search (v8).

        Returns (best pose, best score, runner-up score), where the runner-up
        is the best pose at least `apart_m` from the best one. In a warehouse
        of repeated aisles a scan can fit two places almost equally; then the
        two scores are close and the caller should not trust the best.
        """
        r, a, lx = beams
        if len(r) == 0:
            return None, 0.0, 0.0
        xs = self.ox + np.arange(0.0, self.w * self.res, step)
        ys = self.oy + np.arange(0.0, self.h * self.res, step)
        gx, gy = np.meshgrid(xs, ys)
        gx, gy = gx.ravel(), gy.ravel()
        keep = self.clearance(gx, gy) >= min_clear
        gx, gy = gx[keep], gy[keep]
        if len(gx) == 0:
            return None, 0.0, 0.0
        yaws = np.arange(-math.pi, math.pi, yaw_step)
        best_xy = np.zeros(len(gx))                 # best score per position, any heading
        best_yaw = np.zeros(len(gx))
        for th in yaws:
            s = self._scores(gx, gy, th, r, a, lx)
            better = s > best_xy
            best_xy[better], best_yaw[better] = s[better], th
        k = int(np.argmax(best_xy))
        far = np.hypot(gx - gx[k], gy - gy[k]) >= apart_m
        runner = float(best_xy[far].max()) if far.any() else 0.0
        coarse = (float(gx[k]), float(gy[k]), float(best_yaw[k]))
        pose, s = self.search(coarse, beams, radius=step * 1.5, step=step / 2,
                              yaw_step=yaw_step / 2, min_clear=min_clear * 0.8)
        if s < best_xy[k]:
            pose, s = coarse, float(best_xy[k])
        return pose, s, runner

    def _scores(self, gx, gy, th, r, a, lx):
        c, s = math.cos(th), math.sin(th)
        px, py = gx + lx * c, gy + lx * s
        ex, ey = r * np.cos(th + a), r * np.sin(th + a)
        return self._hits(px[:, None], py[:, None], ex[None, :], ey[None, :]).mean(axis=1)


def yaw_step_deg(yaw_step):
    return int(round(math.degrees(yaw_step)))


def angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def verdict(matcher, pose, beams, radii=(3.0,), gain=0.25, floor=0.6, wide_margin=0.1):
    """(lost?, best pose, current score, best score, radius used).

    Lost = another pose at least 0.5 m or 20 degrees away fits clearly better
    (by `gain`, and to at least `floor`). Radii after the first are only
    tried if the first finds nothing, and a far pose must also beat the best
    pose of the first radius by `wide_margin`: far jumps are where look-alike
    places (the charger row) fool a scan matcher.
    """
    now = matcher.score(pose, beams)
    first = None
    for radius in radii:
        best, s = matcher.search(pose, beams, radius)
        far = (math.hypot(best[0] - pose[0], best[1] - pose[1]) > 0.5
               or angle_diff(best[2], pose[2]) > math.radians(20))
        lost = far and s >= floor and s >= now + gain
        if first is None:
            first = (best, s)
        elif lost:
            lost = s >= first[1] + wide_margin
        if lost:
            return True, best, now, s, radius
    return False, first[0], now, first[1], radii[0]


def lost_check(matcher, pose, beams, min_range=0.7, gain=0.25, floor=0.6):
    """v10 monitor check: lost, or is the scan just blocked? (lost?, best, now, best score)

    Whole-map search with beams of at least `min_range` m (people or robots
    right next to the robot give short beams that, seen from some nearby
    pose, can line up with a rack face). Lost only if a pose 0.5 m or 20 deg
    away from `pose` fits better by `gain` and to at least `floor`. A blocked
    scan fits badly everywhere, so no other pose wins by that much.
    """
    r, a, lx = beams
    keep = r >= min_range
    b = (r[keep], a[keep], lx)
    now = matcher.score(pose, b)
    best, s, _ = matcher.global_search(b)
    far = best is not None and (math.hypot(best[0] - pose[0], best[1] - pose[1]) > 0.5
                                or angle_diff(best[2], pose[2]) > math.radians(20))
    return bool(far and s >= now + gain and s >= floor), best, now, s

