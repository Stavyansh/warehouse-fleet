import math
import os

import numpy as np
from wh_fleet.relocalise import MapMatcher, angle_diff, verdict

MAP = os.path.join(os.path.dirname(__file__), '..', '..', 'wh_nav', 'maps', 'warehouse.yaml')
M = MapMatcher.from_yaml(MAP)
LIDAR_X = 0.15


def fake_scan(pose, blockers=(), n=360, max_r=12.0):
    """Ray-cast the map (and round blockers (x, y, radius)) from the lidar."""
    x, y, th = pose
    lx, ly = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    rs = np.arange(0.12, max_r, 0.02)
    out = np.full(n, np.inf)
    for k, ak in enumerate(a):
        px, py = lx + rs * math.cos(th + ak), ly + rs * math.sin(th + ak)
        hit = M.clearance(px, py) < 0.03
        for bx, by, br in blockers:
            hit |= np.hypot(px - bx, py - by) < br
        idx = np.argmax(hit)
        if hit[idx]:
            out[k] = rs[idx]
    return M.beams(out, -math.pi, 2 * math.pi / n, LIDAR_X, max_r)


TRUTH = (23.05, 8.78, math.radians(125))      # robot5's real pose in the v6 case


def test_map_loads_with_walls():
    assert M.clearance(15.0, 10.5) > 0.4          # middle of an aisle
    assert M.clearance(10.0, 4.0) < 0.05          # partition wall


def test_score_high_at_truth_low_when_wrong():
    b = fake_scan(TRUTH)
    assert M.score(TRUTH, b) > 0.9
    assert M.score((23.65, 3.88, math.radians(-55)), b) < 0.5


def test_flipped_heading_detected_and_recovered():
    b = fake_scan(TRUTH, blockers=[(23.6, 8.2, 0.35)])   # another robot next to it
    wrong = (TRUTH[0] + 1.2, TRUTH[1] - 1.5, TRUTH[2] - math.pi)
    lost, best, now, s, _ = verdict(M, wrong, b)
    assert lost
    assert math.hypot(best[0] - TRUTH[0], best[1] - TRUTH[1]) < 0.2
    assert angle_diff(best[2], TRUTH[2]) < math.radians(5)


def test_no_false_alarm_at_truth_with_robots_around():
    b = fake_scan(TRUTH, blockers=[(23.6, 8.2, 0.35), (22.2, 9.9, 0.35), (24.0, 9.6, 0.35)])
    lost, *_ = verdict(M, TRUTH, b, (3.0, 6.0))
    assert not lost


def test_small_error_is_not_lost():
    b = fake_scan(TRUTH)
    lost, *_ = verdict(M, (TRUTH[0] + 0.2, TRUTH[1], TRUTH[2] + 0.1), b)
    assert not lost


def test_charger_row_prefers_least_change():
    """v6 case: robot5 on the south row; AMCL had the heading wrong. Several
    poses along the row fit; the fix must be the one nearest the estimate,
    not a look-alike 2-6 m away."""
    truth = (15.32, 2.48, -0.07)
    b = fake_scan(truth, blockers=[(16.9, 1.9, 0.35)])
    lost, best, *_ = verdict(M, (15.8, 2.15, -1.7), b, (3.0, 6.0))
    assert lost
    # along a corridor the scan fixes position only loosely; AMCL refines it
    assert math.hypot(best[0] - truth[0], best[1] - truth[1]) < 0.5
    assert angle_diff(best[2], truth[2]) < math.radians(10)


def test_global_search_finds_a_kidnapped_robot():
    """v8: no prior at all; the best pose must be right and clearly ahead
    of the best pose elsewhere."""
    for truth in [(15.0, 10.5, math.radians(30)), (3.6, 5.3, math.radians(108)),
                  (22.7, 4.9, math.radians(119))]:
        pose, s, runner = M.global_search(fake_scan(truth))
        assert math.hypot(pose[0] - truth[0], pose[1] - truth[1]) < 0.3
        assert angle_diff(pose[2], truth[2]) < math.radians(6)
        assert s > 0.9


# v10: people close to the robot block much of the scan.
PEOPLE_CLOSE = [(23.05 + 0.55 * math.cos(t), 8.78 + 0.55 * math.sin(t), 0.25)
                for t in (0.3, 1.6, 2.6, 4.0)]


def test_people_close_drop_score_but_not_score_seen():
    b = fake_scan(TRUTH, blockers=PEOPLE_CLOSE)
    assert M.score(TRUTH, b) < 0.5                 # the v8 lost check would fire
    s = M.score_seen(TRUTH, b)
    assert s is not None and s > 0.9


def test_score_seen_low_when_pose_wrong():
    for wrong in [(23.65, 3.88, math.radians(-55)),            # kidnapped across the partition
                  (TRUTH[0] + 1.2, TRUTH[1] - 1.5, TRUTH[2] - math.pi),
                  (8.0, 1.2, 0.0)]:                          # charger row
        for blockers in ((), PEOPLE_CLOSE[:2]):
            s = M.score_seen(wrong, fake_scan(TRUTH, blockers=blockers))
            assert s is None or s < 0.5, (wrong, s)


def test_score_seen_no_verdict_when_boxed_in():
    ring = [(23.05 + 0.5 * math.cos(t), 8.78 + 0.5 * math.sin(t), 0.25)
            for t in np.arange(0, 2 * math.pi, 0.45)]
    assert M.score_seen(TRUTH, fake_scan(TRUTH, blockers=ring)) is None


def test_lost_check_blocked_scan_is_not_lost():
    from wh_fleet.relocalise import lost_check
    b = fake_scan(TRUTH, blockers=PEOPLE_CLOSE)
    lost, *_ = lost_check(M, TRUTH, b)
    assert not lost


def test_lost_check_finds_kidnap_even_with_people_close():
    from wh_fleet.relocalise import lost_check
    b = fake_scan(TRUTH, blockers=PEOPLE_CLOSE[:2])
    for wrong in [(23.65, 3.88, math.radians(-55)), (TRUTH[0] + 1.5, TRUTH[1], TRUTH[2]),
                  (8.0, 13.5, 0.0)]:
        lost, best, *_ = lost_check(M, wrong, b)
        assert lost, wrong
