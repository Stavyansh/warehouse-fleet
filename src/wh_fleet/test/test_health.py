import math

import numpy as np
from wh_fleet.health import (GIVE_UP_S, LOST_S, PROBE_S, STUCK_S, RobotHealth,
                             escape_plan)


def run(h, t0, t1, pose=(5.0, 5.0, 0.0), commanded=True, score=0.9, soc=0.8, flat=False,
        move=None):
    """Step once a second from t0 to t1; move(t) -> pose overrides `pose`."""
    out = []
    for t in range(t0, t1):
        p = move(t) if move else pose
        for ev in h.step(float(t), p, commanded, score, soc, flat):
            out.append((t, *ev))
    return out


def test_moving_robot_is_fine():
    h = RobotHealth('r')
    assert run(h, 0, 120, move=lambda t: (0.3 * t, 0.0, 0.0)) == []


def test_idle_robot_is_not_stuck():
    h = RobotHealth('r')
    assert run(h, 0, 120, commanded=False) == []


def test_stuck_then_freed_by_escape():
    h = RobotHealth('r')
    ev = run(h, 0, 40)
    assert ev == [(STUCK_S, 'escape', None)]
    ev = run(h, 40, 45, move=lambda t: (5.0 + 0.1 * (t - 39), 5.0, 0.0))
    assert ev[0][1] == 'freed' and h.state == 'ok'


def test_stuck_gives_up_then_recovers_when_it_moves():
    h = RobotHealth('r')
    ev = run(h, 0, 100)
    assert (STUCK_S, 'escape', None) in ev
    assert (STUCK_S + GIVE_UP_S, 'failed', 'stuck') in ev
    assert (STUCK_S + GIVE_UP_S + PROBE_S, 'escape', None) in ev     # probe: fault cleared?
    assert h.failed
    ev = run(h, 100, 105, commanded=False, move=lambda t: (5.5, 5.0, 0.0))
    assert ev[0][1:] == ('recovered', 'stuck') and h.state == 'ok'


def test_lost_searches_then_recovers_after_a_clear_match_and_a_good_fit():
    h = RobotHealth('r')
    ev = run(h, 0, 40, score=0.3)
    assert ev[:2] == [(LOST_S, 'failed', 'lost'), (LOST_S, 'global_search', None)]
    assert (LOST_S + 15, 'global_search', None) in ev
    ev = run(h, 40, 50, score=0.9)              # good fit, but no clear whole-map match
    assert all(e[1] != 'recovered' for e in ev)
    h.confirm()
    ev = run(h, 50, 60, score=0.9)
    assert (55, 'recovered', 'lost') in ev      # GOOD_S = 5 s of good fit after the match


def test_short_bad_fit_is_not_lost():
    h = RobotHealth('r')
    assert run(h, 0, int(LOST_S) - 1, score=0.3, commanded=False) + run(h, 20, 40, score=0.9, commanded=False) == []


def test_battery_fault_reported_at_once_and_cleared_when_charged():
    h = RobotHealth('r')
    ev = run(h, 0, 5, soc=0.04)
    assert ev == [(0, 'failed', 'battery')]
    assert run(h, 5, 10, soc=0.2) == []
    assert run(h, 10, 11, soc=0.31) == [(10, 'recovered', 'battery')]


def test_flat_while_stuck_changes_state_without_a_second_report():
    h = RobotHealth('r')
    run(h, 0, 60)
    assert h.state == 'stuck'
    assert run(h, 60, 62, flat=True) == [] and h.state == 'flat'


def scan_with_walls(front=None, back=None, lidar_x=0.15, n=360):
    """Ranges from a lidar at lidar_x with flat walls `front`/`back` metres
    from the robot centre (perpendicular to its heading)."""
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    r = np.full(n, np.inf)
    c = np.cos(a)
    if front is not None:
        m = c > 1e-6
        r[m] = np.minimum(r[m], (front - lidar_x) / c[m])
    if back is not None:
        m = c < -1e-6
        r[m] = np.minimum(r[m], (-back - lidar_x) / c[m])
    r[r > 12.0] = np.inf
    return r, -math.pi, 2 * math.pi / n, lidar_x


def test_escape_backs_away_from_a_wall_in_front():
    d, dist = escape_plan(*scan_with_walls(front=0.40))
    assert d == -1 and abs(dist - 0.35) < 1e-9


def test_escape_drives_forward_when_backed_against_a_wall():
    d, dist = escape_plan(*scan_with_walls(back=0.38))
    assert d == 1


def test_escape_takes_only_the_room_there_is():
    d, dist = escape_plan(*scan_with_walls(front=0.40, back=0.60))
    assert d == -1 and abs(dist - (0.60 - 0.32 - 0.08)) < 1e-6


def test_escape_refuses_when_boxed_in():
    assert escape_plan(*scan_with_walls(front=0.40, back=0.42)) == (0, 0.0)


def test_nudge_keeps_its_direction_while_there_is_room():
    """In an aisle (room both ways) a lost robot must keep going one way,
    not rock back and forth: more room behind does not flip it."""
    scan = scan_with_walls(front=3.0, back=5.0)
    assert escape_plan(*scan, want=0.5)[0] == -1           # no preference: more room
    assert escape_plan(*scan, want=0.5, prefer=1) == (1, 0.5)
    # the preferred way is blocked: turn round
    d, _ = escape_plan(*scan_with_walls(front=0.6, back=5.0), want=0.5, prefer=1)
    assert d == -1


# v10: check_first - a whole-map check decides between lost and a blocked scan.
from wh_fleet.health import QUIET_S  # noqa: E402


def test_check_first_asks_once_and_waits_for_the_answer():
    h = RobotHealth('r', check_first=True)
    ev = run(h, 0, 30, score=0.3, commanded=False)
    assert ev == [(LOST_S, 'lost_check', None)]       # asked once, no failure yet
    assert not h.failed


def test_check_first_blocked_scan_is_not_lost_and_rests():
    h = RobotHealth('r', check_first=True)
    run(h, 0, 12, score=0.3, commanded=False)
    assert h.check_result(12.0, 5.0, 5.0, lost=False) == []
    assert not h.failed and h.dismissed == 1
    ev = run(h, 12, 12 + int(QUIET_S), score=0.3, commanded=False)
    assert ev == []                                    # quiet after a dismissed check
    ev = run(h, 12 + int(QUIET_S), 12 + int(QUIET_S) + 2, score=0.3, commanded=False)
    assert ev and ev[0][1] == 'lost_check'             # still bad later: ask again


def test_check_first_lost_when_the_search_says_so():
    h = RobotHealth('r', check_first=True)
    run(h, 0, 12, score=0.3, commanded=False)
    ev = h.check_result(12.0, 5.0, 5.0, lost=True)
    assert ev == [('failed', 'lost'), ('global_search', None)]
    assert h.failed


def test_without_check_first_nothing_changes():
    h = RobotHealth('r')
    ev = run(h, 0, 12, score=0.3, commanded=False)
    assert (LOST_S, 'failed', 'lost') in ev
