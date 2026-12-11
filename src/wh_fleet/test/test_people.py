import math

import yaml

from wh_fleet import people_walk as pw
from wh_fleet.graph import SPAWNS, VERTICES


def load_layout():
    import os
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', 'wh_world', 'config', 'layout.yaml')) as f:
        return yaml.safe_load(f)


def clearance(x, y, lay):
    """Distance from (x, y) to the nearest rack, wall or partition."""
    boxes = [tuple(r) for r in lay['racks']]
    sx, sy = lay['size']
    py = lay['partition_y']
    boxes += [(-1, -1, sx + 1, 0), (-1, sy, sx + 1, sy + 1), (-1, 0, 0, sy), (sx, 0, sx + 1, sy)]
    x0 = 0.0
    for a, b in sorted(lay['partition_openings']):
        boxes.append((x0, py - 0.1, a, py + 0.1))
        x0 = b
    boxes.append((x0, py - 0.1, sx, py + 0.1))
    best = math.inf
    for bx0, by0, bx1, by1 in boxes:
        dx = max(bx0 - x, 0, x - bx1)
        dy = max(by0 - y, 0, y - by1)
        best = min(best, math.hypot(dx, dy))
    return best


def test_walk_area_is_rack_area_only():
    vs = pw.walk_vertices()
    assert vs and all(VERTICES[v][1] > 4.5 for v in vs)
    assert not any(v.startswith(('passage', 'pick', 'charger')) for v in vs)


def test_walk_graph_connected():
    adj = pw.walk_graph()
    seen, todo = set(), [next(iter(adj))]
    while todo:
        n = todo.pop()
        if n not in seen:
            seen.add(n)
            todo += [m for m, _ in adj[n]]
    assert seen == set(adj)


def test_start_vertices_seeded_distinct_and_off_robot_spawns():
    a = pw.start_vertices(10, 7)
    assert a == pw.start_vertices(10, 7)
    assert len(set(a)) == 10
    assert not set(a) & {w for w, _ in SPAWNS}


def test_robot_ahead_cone():
    assert pw.robot_ahead(0, 0, 0, [(1.0, 0.0)])
    assert pw.robot_ahead(0, 0, 0, [(0.7, 0.6)])        # ~40 deg off
    assert not pw.robot_ahead(0, 0, 0, [(-1.0, 0.0)])   # behind
    assert not pw.robot_ahead(0, 0, 0, [(0.0, 1.0)])    # beside
    assert not pw.robot_ahead(0, 0, 0, [(2.0, 0.0)])    # too far


def simulate(walker, start, robots=(), seconds=600, dt=0.1):
    x, y = VERTICES[start][:2]
    yaw = 0.0
    path = []
    for _ in range(int(seconds / dt)):
        v, w = walker.step(dt, x, y, yaw, list(robots))
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        path.append((x, y))
    return path


def test_people_walk_and_keep_off_racks_and_walls():
    lay = load_layout()
    for i, s in enumerate(pw.start_vertices(10, 3)):
        path = simulate(pw.Walker(s, i), s)
        moved = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        assert moved > 100, (s, moved)                 # mostly walking, not stuck
        worst = min(clearance(x, y, lay) for x, y in path)
        assert worst > pw.RADIUS, (s, worst)           # body never inside a rack/wall


def test_person_waits_for_robot_then_gives_up():
    wk = pw.Walker('c_a2', 1)
    wk.state, wk.timer = 'dwell', 0.0
    x, y = VERTICES['c_a2'][:2]
    wk.step(0.1, x, y, 0.0, [])                       # picks a goal
    tx, ty = wk.points[0]
    yaw = math.atan2(ty - y, tx - x)
    robot = (x + 0.8 * math.cos(yaw), y + 0.8 * math.sin(yaw))
    v, _ = wk.step(0.1, x, y, yaw, [robot])
    assert v == 0.0 and wk.state == 'yield'
    for _ in range(int(pw.GIVE_UP_S / 0.1) + 2):
        wk.step(0.1, x, y, yaw, [robot])
    assert wk.give_ups == 1 and wk.state == 'walk'


def test_person_sdf_has_plugins():
    s = pw.person_sdf('person_1')
    assert 'VelocityControl' in s and 'OdometryPublisher' in s and 'person_1' in s


def test_blocked_waypoint_avoided_after_giving_up():
    wk = pw.Walker('c_a2', 1)
    wk.state, wk.timer = 'dwell', 0.0
    x, y = VERTICES['c_a2'][:2]
    wk.step(0.1, x, y, 0.0, [])
    blocked = wk.nearest_vertex(*wk.points[0])
    tx, ty = wk.points[0]
    yaw = math.atan2(ty - y, tx - x)
    robot = (x + 0.8 * math.cos(yaw), y + 0.8 * math.sin(yaw))
    for _ in range(int(pw.GIVE_UP_S / 0.1) + 3):
        wk.step(0.1, x, y, yaw, [robot])
    assert wk.give_ups == 1
    assert wk.goal != blocked
    assert blocked not in [wk.nearest_vertex(px, py) for px, py in wk.points]


def test_shortest_path_respects_avoid():
    adj = pw.walk_graph()
    p = pw.shortest_path(adj, 'w_a2', 'e_a2')
    assert 'c_a2' in p
    q = pw.shortest_path(adj, 'w_a2', 'e_a2', avoid={'c_a2'})
    assert q and 'c_a2' not in q
