"""Warehouse layout as obstacle rectangles, for free-space checks (no ROS).

Reads the same layout.yaml as the world generator, so the test code and the
Gazebo world always agree on where the walls and racks are.
"""
import math
import random

import yaml


class Layout:
    def __init__(self, data):
        self.d = data
        self.size = tuple(data['size'])
        self.obstacles = self._obstacles()

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(yaml.safe_load(f))

    def _obstacles(self):
        d = self.d
        w = d['wall']['thickness']
        sx, sy = self.size
        obs = [(-w, -w, sx + w, 0.0), (-w, sy, sx + w, sy + w),
               (-w, 0.0, 0.0, sy), (sx, 0.0, sx + w, sy)]
        py, x = d['partition_y'], 0.0
        for a, b in sorted(d['partition_openings']):
            if a > x:
                obs.append((x, py - w / 2, a, py + w / 2))
            x = b
        if x < sx:
            obs.append((x, py - w / 2, sx, py + w / 2))
        (nx0, nx1), (ny0, ny1) = d['narrow_passage']['x'], d['narrow_passage']['y']
        obs += [(nx0 - w, ny0, nx0, ny1), (nx1, ny0, nx1 + w, ny1)]
        obs += [tuple(r) for r in d['racks']]
        obs += [(x - 0.8, sy - 0.8, x + 0.8, sy) for x, _ in d['pick_stations']]
        obs += [(x - 0.2, 0.0, x + 0.2, 0.25) for x, _ in d['chargers']]
        return obs

    def clearance(self, x, y):
        """Distance from (x, y) to the nearest obstacle (0 if inside one)."""
        best = math.inf
        for x0, y0, x1, y1 in self.obstacles:
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            best = min(best, math.hypot(dx, dy))
        return best

    def sample_goals(self, n, seed, min_clear=0.8, min_step=5.0):
        """n random free poses (x, y, yaw), each >= min_step from the last."""
        rng = random.Random(seed)
        sx, sy = self.size
        goals, last = [], None
        while len(goals) < n:
            x, y = rng.uniform(0, sx), rng.uniform(0, sy)
            if self.clearance(x, y) < min_clear:
                continue
            if last and math.hypot(x - last[0], y - last[1]) < min_step:
                continue
            g = (round(x, 2), round(y, 2), round(rng.uniform(-math.pi, math.pi), 3))
            goals.append(g)
            last = g
        return goals


# Mapping drive (world coordinates): every aisle end, the north strip, the east
# strip, the narrow passage, the dock area, then back through the wide door.
MAPPING_ROUTE = [(14.0, 7.5), (14.0, 13.5), (4.0, 13.5), (4.0, 17.0),
                 (27.0, 17.0), (27.0, 7.5), (24.5, 7.0), (24.5, 1.8),
                 (27.0, 1.8), (4.0, 1.8), (4.0, 7.5)]
