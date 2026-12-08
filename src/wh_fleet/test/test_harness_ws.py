"""The harness's websocket message handling, without ROS (a stand-in node)."""
import json
import threading

from wh_fleet.harness import Harness


class Stub:
    on_ws = Harness.on_ws

    def __init__(self):
        self.lock = threading.Lock()
        self.truth = {'robot1': [], 'robot2': []}
        self.fleet, self.tasks = {}, {}

    def now(self):
        return 5.0


def fleet_msg(robots):
    return json.dumps({'type': 'fleet_state_update', 'data': {'name': 'wh_amr', 'robots': robots}})


def test_fleet_state_kept_for_known_robots():
    h = Stub()
    rs = {'name': 'robot1', 'status': 'idle', 'battery': 0.8,
          'location': {'map': 'L1', 'x': 1.0, 'y': 2.0, 'yaw': 0.0}}
    h.on_ws(fleet_msg({'robot1': rs, 'robot9': rs}))
    assert h.fleet == {'robot1': rs}


def test_task_state_records_first_time_seen():
    h = Stub()
    m = {'type': 'task_state_update',
         'data': {'booking': {'id': 'b1'}, 'status': 'underway', 'assigned_to': {'name': 'robot2'}}}
    h.on_ws(json.dumps(m))
    assert h.tasks['b1'] == {'status': 'underway', 'robot': 'robot2', 'seen': {'underway': 5.0}}


def test_odd_messages_are_ignored():
    h = Stub()
    for raw in ('[1, 2]', '{"type": "fleet_log_update", "data": []}',
                '{"type": "task_state_update", "data": null}',
                '{"type": "fleet_state_update", "data": null}'):
        h.on_ws(raw)
    assert h.fleet == {} and h.tasks == {}


class ViewStub(Stub):
    robot_views = Harness.robot_views

    def __init__(self):
        super().__init__()
        from wh_fleet.allocate import Policy
        self.robots = ['robot1', 'robot2']
        self.chargers = {'robot1': 'charger_1', 'robot2': 'charger_2'}
        self.policy = Policy()


def rs(x, y, status='working', soc=0.8):
    return {'location': {'x': x, 'y': y}, 'status': status, 'battery': soc}


def test_robot_views_job_and_pickup_progress():
    h = ViewStub()
    from wh_fleet.graph import VERTICES
    px, py = VERTICES['e_a1'][:2]
    orders = [{'id': 'o1', 'pickup': 'e_a1', 'dropoff': 'dropoff', 'assigned': 'robot2'}]
    h.fleet = {'robot1': rs(8.0, 1.2, 'idle'), 'robot2': rs(px + 5, py)}
    v = {r['name']: r for r in h.robot_views(orders)}
    assert v['robot1']['free'] and v['robot1']['job'] is None
    assert not v['robot2']['free']
    assert v['robot2']['job'] == {'pickup': 'e_a1', 'dropoff': 'dropoff', 'picked': False}
    h.fleet['robot2'] = rs(px + 0.3, py)              # reaches the pick-up
    h.robot_views(orders)
    h.fleet['robot2'] = rs(px + 4, py)                # and drives on
    v = {r['name']: r for r in h.robot_views(orders)}
    assert v['robot2']['job']['picked']               # stays picked
    orders[0]['outcome'] = 'done'
    v = {r['name']: r for r in h.robot_views(orders)}
    assert v['robot2']['free'] and v['robot2']['job'] is None
