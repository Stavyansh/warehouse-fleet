from wh_fleet.graph import VERTICES
from wh_fleet.metrics import idle_share, order_summary, percentile, stuck_episodes
from wh_fleet.orders import DROPS, PICKS, make_orders


def test_orders_seeded_and_on_graph():
    a, b = make_orders(1, 2.0, 1200), make_orders(1, 2.0, 1200)
    assert a == b and a != make_orders(2, 2.0, 1200)
    assert all(o['pickup'] in VERTICES and o['dropoff'] in VERTICES for o in a)
    assert all(p in VERTICES for p in PICKS + DROPS)
    ts = [o['release_s'] for o in a]
    assert ts == sorted(ts) and 0 < ts[0] and ts[-1] < 1200


def test_order_rate_close_to_requested():
    n = sum(len(make_orders(s, 2.0, 3600)) for s in range(20)) / 20
    assert 110 < n < 130          # 2/min for an hour = 120 on average


def test_percentile():
    assert percentile([1, 2, 3, 4, 5], 50) == 3
    assert percentile([0, 10], 95) == 9.5


def test_idle_share_merges_overlaps():
    orders = [{'robot': 'r1', 'start_s': 0, 'finish_s': 50},
              {'robot': 'r1', 'start_s': 40, 'finish_s': 60}]
    assert abs(idle_share(orders, ['r1', 'r2'], 0, 100) - (1 - 60 / 200)) < 1e-9


def test_stuck_detection():
    still = [(t / 10, 5.0, 5.0, 0.0) for t in range(0, 3000)]           # 300 s parked
    moving = [(t / 10, t / 100, 0.0, 0.0) for t in range(0, 3000)]     # 0.1 m/s
    orders = [{'robot': 'r1', 'start_s': 0, 'finish_s': 299},
              {'robot': 'r2', 'start_s': 0, 'finish_s': 299}]
    ep = stuck_episodes(orders, {'r1': still, 'r2': moving})
    assert [r for r, _ in ep] == ['r1', 'r1']                         # 2 x 120 s windows


def test_order_summary():
    orders = [{'release_s': 0, 'robot': 'r1', 'start_s': 10, 'finish_s': 100, 'outcome': 'done'},
              {'release_s': 50, 'outcome': 'not_started'}]
    track = [(t, t * 0.5, 0.0, 0.0) for t in range(0, 101)]
    s = order_summary(orders, ['r1'], {'r1': track}, 0, 360)
    assert s['done'] == 1 and abs(s['orders_per_hour'] - 10) < 1e-9
    assert s['order_time_mean_s'] == 100 and s['wait_mean_s'] == 10
    assert abs(s['distance_m'] - 50) < 1e-9


def test_lost_episodes():
    from wh_fleet.metrics import lost_episodes
    truth = [(t, 0.0, 0.0, 0.0) for t in range(0, 100)]
    est = [(t, 0.0 if t < 20 or t >= 50 else 3.0, 0.0, 0.0) for t in range(0, 100, 2)]
    assert lost_episodes(est, truth) == [(20, 50)]
    short = [(t, 3.0 if 20 <= t < 26 else 0.0, 0.0, 0.0) for t in range(0, 100, 2)]
    assert lost_episodes(short, truth) == []
    open_end = [(t, 3.0 if t >= 80 else 0.0, 0.0, 0.0) for t in range(0, 100, 2)]
    assert lost_episodes(open_end, truth) == [(80, 98)]


def test_failures_one_of_each_in_order_and_inside_the_window():
    from wh_fleet.orders import make_failures
    for seed in (1, 2, 3, 201):
        f = make_failures(seed, 1200.0)
        assert sorted(x['type'] for x in f) == ['battery', 'drive', 'kidnap']
        ts = [x['t'] for x in f]
        assert ts == sorted(ts) and ts[0] >= 240.0 and ts[-1] <= 1080.0
        assert min(b - a for a, b in zip(ts, ts[1:])) > 0     # one per third
    assert make_failures(1, 1200.0) == make_failures(1, 1200.0)
