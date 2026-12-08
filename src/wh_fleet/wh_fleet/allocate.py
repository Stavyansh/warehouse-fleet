"""My order allocation policy (no ROS), v7.

Open-RMF's default (v6 baseline): every order is auctioned the moment it
arrives. Each robot bids its estimated finish time *including the orders
already queued on it*, the lowest bid wins, and the order joins that robot's
queue. The choice is final, even if another robot becomes free sooner.

Mine is a central dispatcher with three ideas:

1. **Late binding.** Orders wait in one central queue. An order is given to
   a robot only when that robot is free, so no order is stuck behind a
   robot that turned out slow (stuck, lost, charging).
2. **Batch assignment.** Every second, all free robots and all waiting
   orders are matched at once (the assignment problem, solved exactly by
   the Hungarian method), minimising
       time to reach the pick-up (shortest path on the nav graph / speed)
     + a congestion penalty per robot already working in that zone
     - a small credit for how long the order has waited (so none starves).
3. **Battery-aware.** A robot is only given an order it can finish and
   still reach its charger with a reserve left; otherwise it stays parked
   on its charger and charges.

Inputs come from Open-RMF's fleet state (position, battery, status), not
from the simulator's truth.
"""
import heapq
import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from .graph import LANES, ONE_WAY, VERTICES

INFEASIBLE = 1e6


def zone(wp):
    """Area of the warehouse a waypoint is in (for the congestion penalty)."""
    head = wp.split('_')[0]
    if head in ('w', 'c', 'e', 'f'):
        return head
    if head in ('pick', 'n'):
        return 'north'
    return 'south'


class Graph:
    def __init__(self, vertices=VERTICES, lanes=LANES, one_way=ONE_WAY):
        self.xy = {n: (v[0], v[1]) for n, v in vertices.items()}
        self.adj = {n: [] for n in vertices}
        for a, b in lanes:
            d = math.dist(self.xy[a], self.xy[b])
            self.adj[a].append((b, d))
            self.adj[b].append((a, d))
        for a, b in one_way:
            self.adj[a].append((b, math.dist(self.xy[a], self.xy[b])))
        self.dist = {n: self._dijkstra(n) for n in vertices}

    def _dijkstra(self, src):
        d, q = {src: 0.0}, [(0.0, src)]
        while q:
            du, u = heapq.heappop(q)
            if du > d[u]:
                continue
            for v, w in self.adj[u]:
                if du + w < d.get(v, math.inf):
                    d[v] = du + w
                    heapq.heappush(q, (d[v], v))
        return d

    def nearest(self, x, y):
        return min(self.xy, key=lambda n: math.dist(self.xy[n], (x, y)))

    def from_pose(self, x, y, wp):
        """Path length from (x, y) to waypoint wp via the nearest waypoint."""
        n = self.nearest(x, y)
        return math.dist(self.xy[n], (x, y)) + self.dist[n].get(wp, math.inf)


class Policy:
    def __init__(self, graph=None, battery=None, speed=0.5, congest_s=30.0,
                 age_weight=0.2, reserve_soc=0.15):
        self.g = graph or Graph()
        self.battery, self.speed = battery, speed
        self.congest_s, self.age_weight, self.reserve = congest_s, age_weight, reserve_soc

    def can_do(self, robot, order):
        """Enough charge for pick-up, drop-off, then home to the charger + reserve?"""
        if self.battery is None or robot.get('soc') is None:
            return True
        d = (self.g.from_pose(robot['x'], robot['y'], order['pickup'])
             + self.g.dist[order['pickup']][order['dropoff']]
             + self.g.dist[order['dropoff']][robot['charger']])
        return robot['soc'] - self.battery.trip_soc(d, self.speed) >= self.reserve

    def cost(self, robot, order, now, busy_zones):
        travel = self.g.from_pose(robot['x'], robot['y'], order['pickup']) / self.speed
        crowd = self.congest_s * busy_zones.get(zone(order['pickup']), 0)
        age = self.age_weight * max(0.0, now - order['release_s'])
        return travel + crowd - age

    def assign(self, robots, orders, now):
        """robots: [{name, x, y, soc, charger, free, zone}] (zone = where a busy
        robot is working). orders: waiting [{id, pickup, dropoff, release_s}].
        Returns [(order id, robot name)] for this round."""
        free = [r for r in robots if r['free']]
        if not free or not orders:
            return []
        busy_zones = {}
        for r in robots:
            if not r['free'] and r.get('zone'):
                busy_zones[r['zone']] = busy_zones.get(r['zone'], 0) + 1
        c = np.full((len(free), len(orders)), INFEASIBLE)
        for i, r in enumerate(free):
            for j, o in enumerate(orders):
                if self.can_do(r, o):
                    c[i, j] = self.cost(r, o, now, busy_zones)
        rows, cols = linear_sum_assignment(c)
        return [(orders[j]['id'], free[i]['name']) for i, j in zip(rows, cols)
                if c[i, j] < INFEASIBLE / 2]
