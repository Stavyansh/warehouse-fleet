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
