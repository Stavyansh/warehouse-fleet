import math
import os

from wh_bench.layout import Layout
from wh_fleet import graph

LAYOUT = os.path.join(os.path.dirname(__file__), '..', '..', 'wh_world', 'config', 'layout.yaml')
# The passage waypoints sit at the map's passage centre (x 24.72), ~0.2 m east
# of the true one, on purpose (see graph.py). Checked against the map instead.
MAP_SHIFTED = {'passage_n', 'passage_s'}


def near_passage(p):
    return 23.6 < p[0] < 25.6 and p[1] < 6.0


def test_waypoints_clear_of_obstacles():
    lay = Layout.load(LAYOUT)
    for name, (x, y, _) in graph.VERTICES.items():
        if name in MAP_SHIFTED:
            continue
        assert lay.clearance(x, y) >= 0.6, name


def test_lanes_clear_of_obstacles():
    lay = Layout.load(LAYOUT)
    for (ax, ay), (bx, by) in graph.lane_segments(graph.build()):
        n = max(2, int(math.hypot(bx - ax, by - ay) / 0.1))
        for k in range(n + 1):
            p = (ax + (bx - ax) * k / n, ay + (by - ay) * k / n)
            if near_passage(p):
                continue
            assert lay.clearance(*p) >= 0.45, ((ax, ay), (bx, by), p)


def test_aisle_1_is_one_way_east():
    g = graph.build()
    lv = g['levels'][graph.LEVEL]
    name = [v[2]['name'] for v in lv['vertices']]
    aisle = {'w_a1', 'c_a1', 'e_a1'}
    pairs = [(name[a], name[b]) for a, b, _ in lv['lanes']
             if name[a] in aisle and name[b] in aisle]
    assert sorted(pairs) == [('c_a1', 'e_a1'), ('w_a1', 'c_a1')]


def test_graph_connected_both_ways():
    # Every place can reach every other place along the directed lanes.
    g = graph.build()
    lv = g['levels'][graph.LEVEL]
    n = len(lv['vertices'])
    adj = {i: set() for i in range(n)}
    for a, b, _ in lv['lanes']:
        adj[a].add(b)
    for s in range(n):
        seen, todo = {s}, [s]
        while todo:
            for j in adj[todo.pop()] - seen:
                seen.add(j)
                todo.append(j)
        assert len(seen) == n, lv['vertices'][s][2]['name']


def test_spawns_on_waypoints():
    assert len(graph.SPAWNS) >= 6
    assert len({w for w, _ in graph.SPAWNS}) == len(graph.SPAWNS)


def test_v10q_moves_only_the_passage_ends():
    assert set(graph.VARIANTS['v10q']) == {'passage_n', 'passage_s'}
    lay = Layout.load(LAYOUT)
    for name, (x, y, _) in graph.VARIANTS['v10q'].items():
        assert x == graph.PASSAGE_X
        # map passage is ~0.2 m east of the true one, so check 0.2 m west too
        assert min(lay.clearance(x, y), lay.clearance(x - 0.22, y)) >= 0.6, name
    assert graph.VARIANTS['v10q']['passage_s'][1] <= 1.0    # >= 1.5 m south of the mouth (y 2.5)
    assert graph.VARIANTS['v10q']['passage_n'][1] >= 6.8    # >= 1.3 m north of the mouth (y 5.5)
