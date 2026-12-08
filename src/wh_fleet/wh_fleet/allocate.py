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
4. **Lookahead** (added after the first dev runs). Busy robots also take
   part in the matching, as available once their current order is done,
   starting from its drop-off. An order matched to a busy robot waits for
   it; only orders matched to robots free now are sent. Without this, every
   order went at once to some free robot, often one parked far away, so all
   six robots were on the move and jammed the narrow passage. Bidding (RMF)
   avoids that by queueing orders on a robot that will soon be nearby.
5. **A cap on robots working at once** (max_active, added after the second
   dev runs). Even with lookahead, 4-6 robots were often on orders at once
   (RMF's bidding: 2.4-3.5 on average, at most 5), and those were the times
   the fleet jammed at the one-robot-wide passage that nearly every order
   crosses twice. Factories call this a work-in-process limit (CONWIP): new
   work starts only when fewer than max_active jobs are open. Waiting orders
   keep their age credit, so the oldest still go first.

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
                 age_weight=0.2, reserve_soc=0.15, lookahead=True, max_active=None):
        self.g = graph or Graph()
        self.battery, self.speed = battery, speed
        self.congest_s, self.age_weight, self.reserve = congest_s, age_weight, reserve_soc
        self.lookahead = lookahead
        self.max_active = max_active

    def remaining_m(self, robot):
        """Path left on a busy robot's current order (job: pickup, dropoff, picked)."""
        job = robot['job']
        if job.get('picked'):
            return self.g.from_pose(robot['x'], robot['y'], job['dropoff'])
        return (self.g.from_pose(robot['x'], robot['y'], job['pickup'])
                + self.g.dist[job['pickup']][job['dropoff']])

    def agent(self, robot):
        """(robot, seconds until available, path already committed in m,
        waypoint it starts from or None for its current pose)."""
        if robot['free']:
            return robot, 0.0, 0.0, None
        rem = self.remaining_m(robot)
        return robot, rem / self.speed, rem, robot['job']['dropoff']

    def to_pickup_m(self, robot, start, order):
        if start is None:
            return self.g.from_pose(robot['x'], robot['y'], order['pickup'])
        return self.g.dist[start][order['pickup']]

    def can_do(self, robot, order, committed_m=0.0, start=None):
        """Enough charge for what it is already doing, then pick-up, drop-off,
        home to the charger, and still the reserve left?"""
        if self.battery is None or robot.get('soc') is None:
            return True
        d = (committed_m + self.to_pickup_m(robot, start, order)
             + self.g.dist[order['pickup']][order['dropoff']]
             + self.g.dist[order['dropoff']][robot['charger']])
        return robot['soc'] - self.battery.trip_soc(d, self.speed) >= self.reserve

    def cost(self, robot, order, now, busy_zones, wait_s=0.0, start=None):
        travel = wait_s + self.to_pickup_m(robot, start, order) / self.speed
        crowd = self.congest_s * busy_zones.get(zone(order['pickup']), 0)
        age = self.age_weight * max(0.0, now - order['release_s'])
        return travel + crowd - age

    def assign(self, robots, orders, now):
        """robots: [{name, x, y, soc, charger, free, zone, job}] (zone = where
        a busy robot is working; job = its current order {pickup, dropoff,
        picked}). orders: waiting [{id, pickup, dropoff, release_s}].
        Returns [(order id, robot name)] to send now."""
        if not any(r['free'] for r in robots) or not orders:
            return []
        slots = len(orders)
        if self.max_active is not None:
            slots = self.max_active - sum(1 for r in robots if r.get('job'))
            if slots <= 0:
                return []
        busy_zones = {}
        for r in robots:
            if not r['free'] and r.get('zone'):
                busy_zones[r['zone']] = busy_zones.get(r['zone'], 0) + 1
        agents = [self.agent(r) for r in robots
                  if r['free'] or (self.lookahead and r.get('job'))]
        c = np.full((len(agents), len(orders)), INFEASIBLE)
        for i, (r, wait_s, committed, start) in enumerate(agents):
            for j, o in enumerate(orders):
                if self.can_do(r, o, committed, start):
                    c[i, j] = self.cost(r, o, now, busy_zones, wait_s, start)
        rows, cols = linear_sum_assignment(c)
        # orders matched to a busy robot wait for it (decided again next round);
        # of the rest, the cheapest go first while there are free slots
        send = sorted((c[i, j], orders[j]['id'], agents[i][0]['name'])
                      for i, j in zip(rows, cols)
                      if c[i, j] < INFEASIBLE / 2 and agents[i][0]['free'])
        return [(oid, name) for _, oid, name in send[:slots]]
