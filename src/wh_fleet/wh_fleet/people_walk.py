"""People walking through the rack area as moving obstacles (v10). No ROS here.

Each person walks from waypoint to waypoint of the nav graph's rack-area part
(north of the partition, no narrow passage, no pick stations), keeping
`KEEP_RIGHT` m to the right of the lane centre, at `SPEED` m/s. At each goal
they stand for 2-10 s, then pick a new goal at random (seeded).

People give way: a person stops while a robot's centre is within `YIELD_DIST`
m and inside a +-`YIELD_HALF_ANGLE` cone in front of them. A person who has
waited `GIVE_UP_S` s turns round and walks to a new goal instead, so a person
and a robot never wait for each other for ever. The waypoint they were walking
to is then avoided (as a goal and on the way) for `AVOID_S` s, as a person
would keep away from a spot blocked by robots. Without this, people who gave
way to robots queueing at the narrow passage kept turning back into the same
spot: on one dev run half of the 10 people were piled up there for half the
run. People do not react to each other.
"""
import heapq
import math
import random

from .graph import LANES, ONE_WAY, SPAWNS, VERTICES

SPEED = 0.8              # m/s, a slow walk
KEEP_RIGHT = 0.35        # m right of the lane centre
RADIUS = 0.25            # m, person modelled as a 0.5 m wide cylinder
HEIGHT = 1.7
REACHED = 0.25           # m
YIELD_DIST = 1.2         # m, robot centre to person centre
YIELD_HALF_ANGLE = math.radians(50)
GIVE_UP_S = 8.0
DWELL_S = (2.0, 10.0)
AVOID_S = 120.0


def walk_vertices():
    """Waypoints people use: rack area only (y > 4.5), no passage or picks."""
    return sorted(n for n, (x, y, _) in VERTICES.items()
                  if y > 4.5 and not n.startswith(('passage', 'pick', 'charger')))


def walk_graph():
    names = set(walk_vertices())
    adj = {n: [] for n in names}
    for a, b in LANES + ONE_WAY:          # people ignore the one-way rule
        if a in names and b in names:
            d = math.dist(VERTICES[a][:2], VERTICES[b][:2])
            adj[a].append((b, d))
            adj[b].append((a, d))
    return adj


def shortest_path(adj, start, goal, avoid=()):
    """Vertex path start -> goal, not through `avoid` (None if there is none)."""
    dist, prev, q = {start: 0.0}, {}, [(0.0, start)]
    while q:
        d, n = heapq.heappop(q)
        if n == goal:
            break
        if d > dist[n]:
            continue
        for m, w in adj[n]:
            if m in avoid and m != goal:
                continue
            if d + w < dist.get(m, math.inf):
                dist[m], prev[m] = d + w, n
                heapq.heappush(q, (d + w, m))
    if goal not in dist:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(prev[path[-1]])
    return path[::-1]


def offset_points(path, keep_right=KEEP_RIGHT):
    """Aim points along a vertex path, shifted right of each leg's direction."""
    pts = []
    for a, b in zip(path, path[1:]):
        (xa, ya), (xb, yb) = VERTICES[a][:2], VERTICES[b][:2]
        L = math.hypot(xb - xa, yb - ya)
        rx, ry = (yb - ya) / L, -(xb - xa) / L          # right-hand normal
        pts.append((xb + keep_right * rx, yb + keep_right * ry))
    return pts


def start_vertices(count, seed):
    """Distinct start waypoints for `count` people, avoiding robot spawns."""
    taken = {w for w, _ in SPAWNS}
    free = [n for n in walk_vertices() if n not in taken]
    if count > len(free):
        raise ValueError(f'at most {len(free)} people')
    return random.Random(seed).sample(free, count)


def robot_ahead(x, y, yaw, robots, dist=YIELD_DIST, half=YIELD_HALF_ANGLE):
    for rx, ry in robots:
        d = math.hypot(rx - x, ry - y)
        if d < 1e-6:
            return True
        if d < dist:
            bearing = math.atan2(ry - y, rx - x) - yaw
            if abs(math.atan2(math.sin(bearing), math.cos(bearing))) <= half:
                return True
    return False


class Walker:
    """One person. Call step() every dt with the true poses; returns (v, w)."""

    def __init__(self, start, seed):
        self.rng = random.Random(seed)
        self.adj = walk_graph()
        self.at = start
        self.goal = None
        self.points = []
        self.state = 'dwell'
        self.timer = self.rng.uniform(*DWELL_S)
        self.yields = 0          # times this person stopped for a robot
        self.give_ups = 0
        self.t = 0.0
        self.avoid = {}          # vertex -> time until which it is avoided

    def new_goal(self, back_to_vertex=False):
        avoid = {v for v, until in self.avoid.items() if until > self.t}
        options = [n for n in self.adj if n != self.at and n not in avoid]
        path = None
        while options and path is None:
            self.goal = self.rng.choice(options)
            path = shortest_path(self.adj, self.at, self.goal, avoid)
            options.remove(self.goal)
        if path is None:             # boxed in: ignore what is avoided
            self.goal = self.rng.choice([n for n in self.adj if n != self.at])
            path = shortest_path(self.adj, self.at, self.goal)
        self.points = offset_points(path)
        if back_to_vertex:      # mid-lane: return to the lane's vertex first
            self.points.insert(0, tuple(VERTICES[self.at][:2]))
        self.state = 'walk'

    def step(self, dt, x, y, yaw, robots):
        self.t += dt
        if self.state == 'dwell':
            self.timer -= dt
            if self.timer <= 0:
                self.new_goal()
            return 0.0, 0.0
        if self.state == 'yield':
            self.timer += dt
            if not robot_ahead(x, y, yaw, robots):
                self.state = 'walk'
            elif self.timer >= GIVE_UP_S:
                self.give_ups += 1
                if self.points:          # the vertex they were heading for
                    self.avoid[self.nearest_vertex(*self.points[0])] = self.t + AVOID_S
                self.at = self.nearest_vertex(x, y)
                self.avoid.pop(self.at, None)
                self.new_goal(back_to_vertex=True)
                return 0.0, 0.0
            else:
                return 0.0, 0.0
        while self.points and math.hypot(self.points[0][0] - x,
                                         self.points[0][1] - y) < REACHED:
            self.points.pop(0)
        if not self.points:
            self.at = self.goal
            self.state = 'dwell'
            self.timer = self.rng.uniform(*DWELL_S)
            return 0.0, 0.0
        tx, ty = self.points[0]
        err = math.atan2(ty - y, tx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        w = max(-1.5, min(1.5, 2.0 * err))
        if abs(err) < 0.5 and robot_ahead(x, y, yaw, robots):
            self.state, self.timer = 'yield', 0.0
            self.yields += 1
            return 0.0, 0.0
        v = SPEED if abs(err) < 0.5 else 0.0
        return v, w

    def nearest_vertex(self, x, y):
        return min(self.adj, key=lambda n: math.hypot(VERTICES[n][0] - x, VERTICES[n][1] - y))


def person_sdf(name):
    """Gazebo model: an upright cylinder moved by VelocityControl; true pose
    from OdometryPublisher on /model/<name>/odometry (scoring and walking)."""
    m = 70.0
    ixx = m * (3 * RADIUS ** 2 + HEIGHT ** 2) / 12
    izz = m * RADIUS ** 2 / 2
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="body">
      <pose>0 0 {HEIGHT / 2 + 0.01:.3f} 0 0 0</pose>
      <inertial><mass>{m}</mass>
        <inertia><ixx>{ixx:.3f}</ixx><iyy>{ixx:.3f}</iyy><izz>{izz:.3f}</izz></inertia>
      </inertial>
      <collision name="c">
        <geometry><cylinder><radius>{RADIUS}</radius><length>{HEIGHT}</length></cylinder></geometry>
        <surface><friction><ode><mu>0.05</mu><mu2>0.05</mu2></ode></friction></surface>
      </collision>
      <visual name="v">
        <geometry><cylinder><radius>{RADIUS}</radius><length>{HEIGHT}</length></cylinder></geometry>
        <material><ambient>0.9 0.3 0.3 1</ambient><diffuse>0.9 0.3 0.3 1</diffuse></material>
      </visual>
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{name}</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency>
      <dimensions>2</dimensions>
    </plugin>
  </model>
</sdf>
"""
