import math

import pytest

from wh_bench.geometry import compose, inverse, wrap, yaw_from_quat
from wh_bench.loop_drive import LoopFollower, loop_in_odom
from wh_bench.odom_metrics import odom_errors


def test_wrap_and_inverse():
    assert wrap(3 * math.pi) == pytest.approx(-math.pi)
    a = (1.0, 2.0, 0.7)
    assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


def test_yaw_from_quat():
    assert yaw_from_quat(0, 0, math.sin(0.4), math.cos(0.4)) == pytest.approx(0.8)


def test_loop_in_odom_starts_at_origin():
    pts = loop_in_odom(start=(4.0, 7.5, 0.0), loop=[(14.0, 7.5), (4.0, 7.5)], laps=2)
    assert pts == [(10.0, 0.0), (0.0, 0.0)] * 2
    rotated = loop_in_odom(start=(0.0, 0.0, math.pi / 2), loop=[(0.0, 5.0)], laps=1)
    assert rotated[0] == pytest.approx((5.0, 0.0))


def simulate(follower, dt=0.05, steps=20000):
    x = y = th = 0.0
    for _ in range(steps):
        if follower.done:
            break
        v, w = follower.step((x, y, th))
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th = wrap(th + w * dt)
    return x, y, th


def test_follower_closes_the_loop_with_perfect_odometry():
    f = LoopFollower(loop_in_odom(laps=2))
    x, y, _ = simulate(f)
    assert f.done
    assert math.hypot(x, y) < 0.06


def test_perfect_odometry_has_zero_error():
    truth = [(t * 0.1, 4.0 + t * 0.1, 7.5, 0.0) for t in range(50)]
    odom = [(t, x - 4.0, y - 7.5, th) for t, x, y, th in truth]
    r = odom_errors(odom, truth)
    assert r['final_pos_err_m'] == pytest.approx(0.0, abs=1e-9)
    assert r['distance_m'] == pytest.approx(4.9)


def test_known_offset_and_heading_error():
    # Truth drives east along y=0; odom thinks it drifted 0.1 m left and 2 deg.
    truth = [(float(t), float(t), 0.0, 0.0) for t in range(11)]
    odom = [(float(t), float(t), 0.01 * t, math.radians(0.2 * t)) for t in range(11)]
    r = odom_errors(odom, truth)
    assert r['final_pos_err_m'] == pytest.approx(0.1)
    assert r['final_yaw_err_deg'] == pytest.approx(2.0)
    assert r['drift_pct'] == pytest.approx(1.0)


def test_rotated_start_frame():
    # Robot starts facing north at (2, 3); odom x-axis is world y-axis.
    truth = [(0.0, 2.0, 3.0, math.pi / 2), (1.0, 2.0, 4.0, math.pi / 2)]
    odom = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0)]
    assert odom_errors(odom, truth)['final_pos_err_m'] == pytest.approx(0.0, abs=1e-9)
