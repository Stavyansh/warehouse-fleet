import math

from wh_fleet.allocate import Graph, Policy, zone
from wh_fleet.battery import Battery, BatteryParams
from wh_fleet.graph import VERTICES

P = BatteryParams()


def robot(name, wp, soc=1.0, free=True, z=None):
    x, y = VERTICES[wp][:2]
    k = int(name[5:])
    return {'name': name, 'x': x, 'y': y, 'soc': soc, 'charger': f'charger_{k}',
            'free': free, 'zone': z}


def order(oid, pickup, t=0.0):
    return {'id': oid, 'pickup': pickup, 'dropoff': 'dropoff', 'release_s': t}


def test_battery_drain_and_charge():
    b = Battery(P, soc=0.5)
    b.step(100.0, 0.0, at_charger=False)            # idle: ambient only
    assert math.isclose(b.soc, 0.5 - 20.0 * 100 / P.capacity_j)
    s = b.soc
    b.step(100.0, 0.6, at_charger=False)            # driving drains more
    assert s - b.soc > 20.0 * 100 / P.capacity_j * 1.5
    s = b.soc
    assert b.step(100.0, 0.0, at_charger=True)      # still at charger: charging
    assert math.isclose(b.soc, s + (240.0 - 20.0) * 100 / P.capacity_j)
    assert not b.step(1.0, 0.5, at_charger=True)    # passing by does not charge


def test_battery_clamps():
    b = Battery(P, soc=0.001)
    b.step(1000.0, 0.8, at_charger=False)
    assert b.soc == 0.0 and b.flat
    b = Battery(P, soc=0.999)
    b.step(1000.0, 0.0, at_charger=True)
    assert b.soc == 1.0


def test_trip_soc_matches_drain():
    b = Battery(P, soc=1.0)
    for _ in range(100):
        b.step(1.0, 0.5, at_charger=False)          # 50 m at 0.5 m/s
    assert math.isclose(1.0 - b.soc, P.trip_soc(50.0, 0.5), rel_tol=1e-9)


def test_params_from_fleet_config():
    cfg = {'battery_system': {'voltage': 24.0, 'capacity': 2.0, 'charging_current': 5.0},
           'mechanical_system': {'mass': 30.0, 'moment_of_inertia': 2.0,
                                 'friction_coefficient': 0.1},
           'ambient_system': {'power': 10.0}}
    p = BatteryParams.from_fleet_config(cfg)
    assert p.capacity_j == 24 * 2 * 3600 and p.charge_w == 120 and p.mass == 30


def test_graph_respects_one_way_aisle():
    g = Graph()
    assert math.isclose(g.dist['w_a1']['c_a1'], 10.0)           # east-bound: direct
    assert g.dist['c_a1']['w_a1'] > 10.0                        # west-bound: round
    assert all(math.isfinite(d) for d in g.dist['dropoff'].values())
    assert len(g.dist['dropoff']) == len(VERTICES)


def test_nearest_robot_gets_the_order():
    pol = Policy(battery=P)
    robots = [robot('robot1', 'w_a3'), robot('robot2', 'f_3')]
    assert pol.assign(robots, [order('o1', 'e_a3')], now=0.0) == [('o1', 'robot2')]


def test_batch_beats_greedy():
    # Greedy in order would give o1 to its nearest robot (robot2) and send
    # robot1 across the building for o2. The joint match is cheaper.
    pol = Policy(battery=P, age_weight=0.0)
    robots = [robot('robot1', 'c_a2'), robot('robot2', 'e_a2')]
    orders = [order('o1', 'e_a3'), order('o2', 'f_3')]
    got = dict(pol.assign(robots, orders, now=0.0))
    cost = sum(pol.cost(r, o, 0.0, {}) for r in robots for o in orders
               if got[o['id']] == r['name'])
    worst = max(sum(pol.cost(r, o, 0.0, {}) for r, o in zip(robots, perm))
                for perm in (orders, orders[::-1]))
    assert len(got) == 2 and cost <= worst


def test_busy_robots_and_late_binding():
    pol = Policy(battery=P)
    robots = [robot('robot1', 'e_a3', free=False, z='e'), robot('robot2', 'w_a1')]
    # robot1 is closer but busy: the order waits for no one, robot2 takes it
    assert pol.assign(robots, [order('o1', 'e_a2')], now=0.0) == [('o1', 'robot2')]
    assert pol.assign(robots[:1], [order('o1', 'e_a2')], now=0.0) == []


def test_low_battery_robot_is_skipped():
    pol = Policy(battery=P)
    robots = [robot('robot1', 'f_3', soc=0.16), robot('robot2', 'w_a1', soc=0.9)]
    assert pol.assign(robots, [order('o1', 'f_2')], now=0.0) == [('o1', 'robot2')]
    assert pol.assign(robots[:1], [order('o1', 'f_2')], now=0.0) == []


def test_congestion_penalty_spreads_robots():
    pol = Policy(battery=P, congest_s=200.0, age_weight=0.0)
    robots = [robot('robot1', 'c_a2'), robot('robot3', 'e_a2', free=False, z='e'),
              robot('robot4', 'e_a3', free=False, z='e')]
    got = pol.assign(robots, [order('o1', 'e_a2'), order('o2', 'w_a2')], now=0.0)
    assert got == [('o2', 'robot1')]


def test_old_orders_are_not_starved():
    pol = Policy(battery=P, age_weight=0.2)
    robots = [robot('robot1', 'c_a2')]
    near, old = order('o1', 'c_a3', t=900.0), order('o0', 'w_a3', t=0.0)
    assert pol.assign(robots, [near, old], now=1000.0) == [('o0', 'robot1')]
    assert zone('pick_2') == 'north' and zone('charger_3') == 'south'


def busy(name, wp, pickup, picked, soc=1.0):
    r = robot(name, wp, soc=soc, free=False, z=zone(pickup))
    r['job'] = {'pickup': pickup, 'dropoff': 'dropoff', 'picked': picked}
    return r


def test_lookahead_waits_for_a_robot_about_to_free_up_nearby():
    # robot2 is 3 m from the drop-off with its load; e_a1 is 10 m from the
    # drop-off but 25 m from robot1's charger: better to wait for robot2
    robots = [robot('robot1', 'charger_1'), busy('robot2', 'passage_s', 'f_3', picked=True)]
    assert Policy().assign(robots, [order('o1', 'e_a1')], now=0.0) == []
    # the first design (no lookahead) sends the parked robot at once
    assert Policy(lookahead=False).assign(robots, [order('o1', 'e_a1')], now=0.0) == \
        [('o1', 'robot1')]


def test_lookahead_does_not_wait_for_a_robot_far_from_done():
    # robot2 has not picked up yet (pick_1, far north): a long wait
    robots = [robot('robot1', 'charger_1'), busy('robot2', 'dropoff', 'pick_1', picked=False)]
    assert Policy().assign(robots, [order('o1', 'e_a1')], now=0.0) == [('o1', 'robot1')]


def test_lookahead_splits_orders_between_now_and_soon():
    robots = [robot('robot1', 'charger_1'), busy('robot2', 'passage_s', 'f_3', picked=True)]
    plan = Policy().assign(robots, [order('oe', 'e_a1'), order('ow', 'w_a1')], now=0.0)
    assert plan == [('ow', 'robot1')]       # oe waits for robot2


def test_lookahead_counts_the_current_job_against_the_battery():
    # robot2 would be near, but after its current order it lacks the charge
    robots = [robot('robot1', 'charger_1'),
              busy('robot2', 'dropoff', 'pick_1', picked=False, soc=0.17)]
    pol = Policy(battery=P)
    r2 = pol.agent(robots[1])
    assert not pol.can_do(robots[1], order('o1', 'e_a1'), r2[2], r2[3])
    assert pol.assign(robots, [order('o1', 'e_a1')], now=0.0) == [('o1', 'robot1')]


def test_cap_on_robots_working_at_once():
    robots = [robot('robot1', 'charger_1'), robot('robot2', 'charger_2'),
              busy('robot3', 'dropoff', 'pick_1', picked=False)]
    orders = [order('oa', 'w_a1'), order('ob', 'c_a1')]
    assert len(Policy().assign(robots, orders, now=0.0)) == 2
    plan = Policy(max_active=2).assign(robots, orders, now=0.0)
    assert len(plan) == 1                       # robot3 is busy: one slot left
    full = Policy(max_active=2).assign(robots, orders, now=0.0)
    assert full == plan                         # same choice every round
    robots.append(busy('robot4', 'dropoff', 'pick_1', picked=False))
    assert Policy(max_active=2).assign(robots, orders, now=0.0) == []


def test_cap_sends_the_cheapest_first():
    # one slot: the order nearest a free robot goes first
    robots = [robot('robot1', 'charger_1')]
    near, far = order('near', 'w_a1'), order('far', 'f_3')
    assert Policy(max_active=1).assign(robots, [far, near], now=0.0) == [('near', 'robot1')]
