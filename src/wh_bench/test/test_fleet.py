import math

import numpy as np

from wh_bench.fleet_metrics import episodes, outline, pair_gaps, summarise_gaps


def test_outline_gap_side_by_side():
    # Two robots facing +x, 1.0 m apart sideways: gap = 1.0 - 2 * 0.28.
    d = outline(0, 0, 0).distance(outline(0, 1.0, 0))
    assert math.isclose(d, 1.0 - 0.56, abs_tol=1e-9)


def test_pair_gaps_and_contact():
    t = np.arange(0, 10, 0.1)
    a = [(ti, 0.0, 0.0, 0.0) for ti in t]
    # b drives in from x = 5 to x = 0.5 and back out: front-to-front at 0.5 m
    # centre distance means overlap (0.64 m long robots).
    xb = 5 - 4.5 * np.sin(np.pi * t / 10)
    b = [(ti, xi, 0.0, math.pi) for ti, xi in zip(t, xb)]
    grid, gaps = pair_gaps({'r1': a, 'r2': b})
    g = gaps[('r1', 'r2')]
    assert np.nanmin(g) == 0.0
    s = summarise_gaps(gaps)
    assert s['contacts'] == 1 and s['near_misses'] == 1


def test_gap_in_track_is_nan():
    a = [(t, 0.0, 0.0, 0.0) for t in np.arange(0, 10, 0.1)]
    b = [(t, 3.0, 0.0, 0.0) for t in np.arange(0, 4, 0.1)] + \
        [(t, 3.0, 0.0, 0.0) for t in np.arange(7, 10, 0.1)]
    _, gaps = pair_gaps({'a': a, 'b': b})
    g = gaps[('a', 'b')]
    assert np.isnan(g).sum() > 20


def test_episodes():
    g = np.array([1, 0.2, 0.1, 1, np.nan, 0.2, 1])
    assert episodes(g, 0.3) == 2
