"""Open-RMF navigation graph for the warehouse (no ROS).

The graph is where RMF lets robots drive: named waypoints joined by lanes.
RMF plans every robot's route along these lanes and books the time each robot
spends on each piece of floor, so it can make one robot wait for another.

Coordinates are map coordinates (= world, see make_map.sh), except the narrow
passage: the saved map has it at x 24.22..25.22, about 0.2 m east of the true
24..25, and robots localise on the map, so its waypoints use the map's centre.

    ros2 run wh_fleet make_graph <out nav_graph.yaml> [variant]

Variants (environment variable WH_GRAPH, or the second argument):
  v1   (default) the graph used for v5-v9.
  v10q passage end points moved 0.5 m further from the passage mouths
       (passage_s y 1.5 -> 1.0, passage_n y 6.3 -> 6.8). In v9 a robot that
       stopped and turned on passage_s, 1 m from the mouth, was often hit by a
       follower coming out of the passage. Same lanes.
"""
import math
import os
import sys

import yaml

LEVEL = 'L1'
PASSAGE_X = 24.72   # centre of the narrow passage in the saved map

# name: (x, y, extra vertex params)
VERTICES = {
    # west column (x 4, in front of the rack blocks)
    'w_south': (4.0, 2.5, {}), 'w_corr': (4.0, 4.75, {}),
    'w_a1': (4.0, 7.5, {}), 'w_a2': (4.0, 10.5, {}), 'w_a3': (4.0, 13.5, {}),
    'w_north': (4.0, 17.0, {}),
    # cross aisle between the two rack blocks (x 13..15)
    'c_corr': (14.0, 4.75, {}), 'c_a1': (14.0, 7.5, {}), 'c_a2': (14.0, 10.5, {}),
    'c_a3': (14.0, 13.5, {}), 'c_north': (14.0, 17.0, {}),
    # east of the racks (x 22..24)
    'e_corr': (23.0, 4.75, {}), 'e_a1': (23.0, 7.5, {}), 'e_a2': (23.0, 10.5, {}),
    'e_a3': (23.0, 13.5, {}), 'e_north': (23.0, 17.0, {}),
    # far east column
    'f_1': (27.0, 7.5, {}), 'f_2': (27.0, 10.5, {}), 'f_3': (27.0, 13.5, {}),
    'f_north': (27.0, 17.0, {}),
    # north row and pick stations
    'n_8': (8.0, 17.0, {}),
    'pick_1': (8.0, 18.3, {}), 'pick_2': (15.0, 18.3, {}), 'pick_3': (22.0, 18.3, {}),
    # narrow passage ends
    'passage_n': (PASSAGE_X, 6.3, {}), 'passage_s': (PASSAGE_X, 1.5, {}),
    # south (dock) area and drop-off
    's_8': (8.0, 2.5, {}), 's_10': (10.0, 2.5, {}), 's_12': (12.0, 2.5, {}),
    's_14': (14.0, 2.5, {}), 's_16': (16.0, 2.5, {}), 's_18': (18.0, 2.5, {}),
    's_22': (22.0, 2.5, {}), 'dropoff': (28.0, 2.0, {}),
}
VARIANTS = {
    'v1': {},
    'v10q': {'passage_n': (PASSAGE_X, 6.8, {}), 'passage_s': (PASSAGE_X, 1.0, {})},
}
VARIANT = os.environ.get('WH_GRAPH', 'v1')
VERTICES.update(VARIANTS[VARIANT])

CHARGER_X = [8.0, 10.0, 12.0, 14.0, 16.0, 18.0]
for k, cx in enumerate(CHARGER_X, 1):
    VERTICES[f'charger_{k}'] = (cx, 1.2, {'is_charger': True, 'is_parking_spot': True})

# Two-way lanes.
LANES = [
    ('w_south', 'w_corr'), ('w_corr', 'w_a1'), ('w_a1', 'w_a2'), ('w_a2', 'w_a3'),
    ('w_a3', 'w_north'),
    ('c_corr', 'c_a1'), ('c_a1', 'c_a2'), ('c_a2', 'c_a3'), ('c_a3', 'c_north'),
    ('e_corr', 'e_a1'), ('e_a1', 'e_a2'), ('e_a2', 'e_a3'), ('e_a3', 'e_north'),
    ('f_1', 'f_2'), ('f_2', 'f_3'), ('f_3', 'f_north'),
    ('w_corr', 'c_corr'), ('c_corr', 'e_corr'),                       # south corridor
    ('w_a2', 'c_a2'), ('c_a2', 'e_a2'), ('e_a2', 'f_2'),              # aisle 2
    ('w_a3', 'c_a3'), ('c_a3', 'e_a3'), ('e_a3', 'f_3'),              # aisle 3
    ('e_a1', 'f_1'),
    ('w_north', 'n_8'), ('n_8', 'c_north'), ('c_north', 'e_north'), ('e_north', 'f_north'),
    ('n_8', 'pick_1'), ('c_north', 'pick_2'), ('e_north', 'pick_3'),
    ('passage_n', 'e_a1'), ('passage_n', 'f_1'), ('passage_n', 'passage_s'),
    ('w_south', 's_8'), ('s_8', 's_10'), ('s_10', 's_12'), ('s_12', 's_14'),
    ('s_14', 's_16'), ('s_16', 's_18'), ('s_18', 's_22'), ('s_22', 'passage_s'),
    ('passage_s', 'dropoff'),
] + [(f'charger_{k}', f's_{int(cx)}') for k, cx in enumerate(CHARGER_X, 1)]

# One-way lanes: aisle 1 (y 6.5..8.5) is east-bound only.
ONE_WAY = [('w_a1', 'c_a1'), ('c_a1', 'e_a1')]

# Robot k starts on waypoint SPAWNS[k-1], facing yaw (rad). RMF needs each robot
# to start on (or within 0.3 m of) the graph.
SPAWNS = [('w_a1', 0.0), ('f_2', math.pi), ('s_12', 0.0), ('w_a3', 0.0),
          ('f_3', math.pi), ('s_18', 0.0), ('n_8', 0.0), ('e_north', math.pi)]

# Places a task may send a robot to: every waypoint except the chargers.
PLACES = sorted(n for n in VERTICES if not n.startswith('charger'))


def spawn_poses():
    return [(VERTICES[w][0], VERTICES[w][1], yaw) for w, yaw in SPAWNS]


def build():
    names = list(VERTICES)
    idx = {n: i for i, n in enumerate(names)}
    vertices = [[VERTICES[n][0], VERTICES[n][1], {'name': n, **VERTICES[n][2]}]
                for n in names]
    lanes = []
    for a, b in LANES:
        lanes += [[idx[a], idx[b], {}], [idx[b], idx[a], {}]]
    lanes += [[idx[a], idx[b], {}] for a, b in ONE_WAY]
    return {'building_name': 'warehouse',
            'levels': {LEVEL: {'vertices': vertices, 'lanes': lanes}}}


def lane_segments(graph):
    vs = graph['levels'][LEVEL]['vertices']
    return [((vs[a][0], vs[a][1]), (vs[b][0], vs[b][1]))
            for a, b, _ in graph['levels'][LEVEL]['lanes']]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'nav_graph.yaml'
    if len(sys.argv) > 2 and sys.argv[2] != VARIANT:
        sys.exit(f'run as WH_GRAPH={sys.argv[2]} ros2 run wh_fleet make_graph {out} {sys.argv[2]}')
    with open(out, 'w') as f:
        f.write(f'# Generated by wh_fleet/graph.py (variant {VARIANT}). Do not edit; change graph.py.\n')
        yaml.safe_dump(build(), f, sort_keys=False)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
