import math
import os

import pytest

from wh_bench.layout import MAPPING_ROUTE, Layout

LAYOUT = os.path.join(os.path.dirname(__file__), '..', '..', 'wh_world', 'config',
                      'layout.yaml')


@pytest.fixture(scope='module')
def lay():
    return Layout.load(LAYOUT)


def test_clearance(lay):
    assert lay.clearance(9.5, 6.0) == 0.0             # inside a rack
    assert lay.clearance(9.5, 7.5) == pytest.approx(1.0)   # middle of a 2 m aisle
    assert lay.clearance(24.5, 4.0) == pytest.approx(0.5)  # middle of narrow passage


def test_goals_are_free_seeded_and_spaced(lay):
    g1 = lay.sample_goals(20, seed=1)
    assert g1 == lay.sample_goals(20, seed=1)
    assert g1 != lay.sample_goals(20, seed=2)
    assert all(lay.clearance(x, y) >= 0.8 for x, y, _ in g1)
    assert all(math.hypot(a[0] - b[0], a[1] - b[1]) >= 5.0 for a, b in zip(g1, g1[1:]))


def test_mapping_route_is_drivable(lay):
    # Sample along each leg: the robot (half-width 0.28 m) must fit everywhere.
    pts = [(4.0, 7.5)] + MAPPING_ROUTE
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        for i in range(51):
            t = i / 50
            assert lay.clearance(x0 + t * (x1 - x0), y0 + t * (y1 - y0)) > 0.3


def test_nav_metrics():
    import numpy as np
    from wh_bench.nav_metrics import loc_errors, path_length, summarise
    assert path_length([(0, 0, 0), (1, 3, 4), (2, 3, 5)]) == 6.0
    truth = [(0.0, 0.0, 0.0, 0.0), (10.0, 10.0, 0.0, 0.0)]
    est = [(5.0, 5.0, 0.3, 0.1), (20.0, 0.0, 0.0, 0.0)]   # second is outside truth span
    pos, yaw = loc_errors(est, truth)
    assert pos.tolist() == pytest.approx([0.3]) and yaw.tolist() == pytest.approx([0.1])
    s = summarise([
        {'success': True, 'time_s': 10.0, 'path_m': 6.0, 'straight_m': 5.0,
         'loc_pos': np.array([0.1, 0.3])},
        {'success': False, 'time_s': 99.0, 'path_m': 1.0, 'straight_m': 5.0,
         'loc_pos': np.array([0.5])}])
    assert s['success_rate'] == 0.5 and s['mean_time_s'] == 10.0
    assert s['path_ratio'] == pytest.approx(1.2) and s['loc_err_max_m'] == 0.5


def test_footprint_clearance(lay):
    from wh_bench.nav_metrics import footprint_points, min_footprint_clearance
    pts = footprint_points((0.0, 0.0, 0.0))
    assert max(abs(x) for x, _ in pts) == pytest.approx(0.32)
    assert max(abs(y) for _, y in pts) == pytest.approx(0.28)
    # Robot centred in a 2 m aisle, facing along it: 1.0 - 0.28 m to each rack.
    assert min_footprint_clearance(lay, [(0, 9.5, 7.5, 0.0)], every=1) == pytest.approx(0.72)
    # Same spot turned 90 degrees: the long side now faces the racks.
    assert min_footprint_clearance(lay, [(0, 9.5, 7.5, math.pi / 2)],
                                   every=1) == pytest.approx(0.68)


def test_smoothness():
    from wh_bench.nav_metrics import smoothness
    straight = [(i * 0.02, i * 0.01, 0.0, 0.0) for i in range(200)]
    acc, turn = smoothness(straight)
    assert acc == pytest.approx(0.0) and turn == pytest.approx(0.0)
    # Constant turn rate 0.5 rad/s while driving 0.5 m/s: zero angular acceleration,
    # 1 rad per metre = 57.3 deg/m.
    arc = [(i * 0.02, 0.0, 0.0, 0.5 * i * 0.02) for i in range(200)]
    arc = [(t, math.sin(th), 1 - math.cos(th), th) for t, _, _, th in arc]
    acc, turn = smoothness(arc)
    assert acc == pytest.approx(0.0, abs=1e-6) and turn == pytest.approx(57.3, abs=0.2)
