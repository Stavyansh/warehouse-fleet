"""v6 metrics harness: release a frozen order stream into Open-RMF and record
what happens.

Each order is sent at its release time as a *dispatch* request: a patrol over
[pickup, dropoff] with no robot named, so RMF's dispatcher picks the robot
(its default allocation: robots bid with their estimated finish time, the
earliest finish wins). v7 replaces that choice with my own policy.

Recorded per order: release, assigned robot, first time seen underway, finish
and outcome (from RMF's task state updates over the websocket). Also every
robot's true track (for distance, idle time, stuck robots, contacts).

v7 adds -p policy:=mine: orders wait in a central queue and my dispatcher
(allocate.py) gives each one to a robot by name when a robot is free. It
sees only what RMF reports about each robot (fleet state: position,
battery, status), never the simulator's truth. Every run also records the
fleet state (battery, status) once a second.

    ros2 run wh_fleet harness --ros-args -p use_sim_time:=true \
        -p scenario:=<orders.yaml> -p robots:=6 -p out:=data/logs/v6_x \
        [-p policy:=rmf|mine|mine_v1|mine_v2] [-p max_active:=3] \
        [-p fleet_config:=fleet_v7.yaml]
"""
import asyncio
import json
import math
import threading
import time
import uuid

import rclpy
import websockets
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_task_msgs.msg import ApiRequest, ApiResponse

from .allocate import Policy, zone
from .battery import BatteryParams
from .tasks import QOS, patrol_request

TERMINAL = ('completed', 'failed', 'canceled', 'killed')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def dispatch_request(places, request_id=None):
    """(request_id, ApiRequest): a patrol over `places` that RMF allocates."""
    rid = request_id or f'order_{uuid.uuid4().hex[:8]}'
    body = {'type': 'dispatch_task_request',
            'request': {'unix_millis_earliest_start_time': 0,
                        'category': 'patrol',
                        'description': {'places': list(places), 'rounds': 1}}}
    msg = ApiRequest()
    msg.request_id = rid
    msg.json_msg = json.dumps(body)
    return rid, msg


class Harness(Node):
    def __init__(self):
        super().__init__('wh_harness_v6')
        self.sc = yaml.safe_load(open(self.declare_parameter('scenario', '').value))
        n = self.declare_parameter('robots', 6).value
        self.out = self.declare_parameter('out', 'data/logs/v6').value
        self.port = self.declare_parameter('ws_port', 7878).value
        self.policy_name = self.declare_parameter('policy', 'rmf').value
        cfg = self.declare_parameter('fleet_config', 'fleet_v7.yaml').value
        if '/' not in cfg:
            cfg = f"{get_package_share_directory('wh_fleet')}/config/{cfg}"
        rmf_fleet = yaml.safe_load(open(cfg))['rmf_fleet']
        self.chargers = {r: v['charger'] for r, v in rmf_fleet['robots'].items()}
        battery = (BatteryParams.from_fleet_config(rmf_fleet)
                   if rmf_fleet.get('account_for_battery_drain') else None)
        # 'mine' = my dispatcher (lookahead + at most max_active robots on
        # orders); earlier designs kept to reproduce the dev runs:
        # 'mine_v1' = free robots only, 'mine_v2' = lookahead, no cap
        cap = self.declare_parameter('max_active', 3).value
        variant = {'mine_v1': {'lookahead': False}, 'mine_v2': {'lookahead': True},
                   'mine': {'lookahead': True, 'max_active': cap}}
        self.policy = Policy(battery=battery, **variant.get(self.policy_name, {}))
        self.fleet = {}       # robot -> latest RMF robot state (from fleet_state_update)
        self.fleet_log = []   # (t, robot, battery, status) once a second
        self.refused = set()  # request ids RMF refused
        self.ws_errors = 0    # websocket messages that failed to parse
        self.robots = [f'robot{k}' for k in range(1, n + 1)]
        group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.truth = {r: [] for r in self.robots}
        for r in self.robots:
            self.create_subscription(Odometry, f'/{r}/ground_truth',
                                     lambda m, r=r: self.on_truth(r, m), 50,
                                     callback_group=group)
        # AMCL's estimate, for scoring only (how often and how long a robot is lost)
        self.amcl = {r: [] for r in self.robots}
        amcl_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in self.robots:
            self.create_subscription(PoseWithCovarianceStamped, f'/{r}/amcl_pose',
                                     lambda m, r=r: self.on_amcl(r, m), amcl_qos,
                                     callback_group=group)
        self.api = self.create_publisher(ApiRequest, '/task_api_requests', QOS)
        self.create_subscription(ApiResponse, '/task_api_responses', self.on_response, 50,
                                 callback_group=group)
        self.booking = {}     # request id -> RMF booking id
        self.tasks = {}       # booking id -> {'status', 'robot', 'seen': {status: t}}
        threading.Thread(target=self.ws_server, daemon=True).start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, r, m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            tr = self.truth[r]
            if not tr or t - tr[-1][0] >= 0.1:
                tr.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

    def on_amcl(self, r, m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.amcl[r].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

    def on_response(self, msg):
        try:
            bid = json.loads(msg.json_msg)['state']['booking']['id']
        except (ValueError, KeyError, TypeError):
            if not msg.request_id.startswith('cancel_'):
                self.get_logger().warn(f'request {msg.request_id} refused: {msg.json_msg}')
                with self.lock:
                    self.refused.add(msg.request_id)
            return
        with self.lock:
            self.booking[msg.request_id] = bid

    def on_ws(self, raw):
        """One message from RMF's websocket: keep fleet and task states."""
        d = json.loads(raw)
        if not isinstance(d, dict):
            return
        if d.get('type') == 'fleet_state_update':
            robots = (d.get('data') or {}).get('robots') or {}
            with self.lock:
                for name, rs in robots.items():
                    if name in self.truth:
                        self.fleet[name] = rs
            return
        if d.get('type') != 'task_state_update':
            return
        data = d.get('data') or {}
        bid, st = (data.get('booking') or {}).get('id'), data.get('status')
        if not (bid and st):
            return
        robot = (data.get('assigned_to') or {}).get('name')
        with self.lock:
            rec = self.tasks.setdefault(bid, {'status': None, 'robot': None, 'seen': {}})
            rec['status'] = st
            rec['robot'] = robot or rec['robot']
            rec['seen'].setdefault(st, self.now())

    def ws_server(self):
        # A message that fails to parse is logged and skipped. An exception in
        # the handler would close the connection (code 1011); the adapter then
        # reconnects every second and the harness misses most updates.
        async def handler(ws, *_):
            async for raw in ws:
                try:
                    self.on_ws(raw)
                except Exception as e:          # noqa: BLE001 (keep the link up)
                    self.ws_errors += 1
                    if self.ws_errors <= 5:
                        self.get_logger().error(
                            f'bad websocket message ({type(e).__name__}: {e}): {str(raw)[:300]}')

        async def serve():
            async with websockets.serve(handler, 'localhost', self.port, max_size=None):
                await asyncio.Future()
        asyncio.run(serve())

    def wait_ready(self, limit_s=180.0):
        """True once every robot's true pose arrives and RMF's fleet state
        lists every robot. False after `limit_s` (truth) or 90 s (fleet state)
        of wall time without them, so the run script can restart instead of
        waiting out its whole timeout."""
        self.get_logger().info(f'waiting for {self.robots}')
        w0 = time.monotonic()
        while rclpy.ok() and not all(self.truth[r] for r in self.robots):
            if time.monotonic() - w0 > limit_s:
                missing = [r for r in self.robots if not self.truth[r]]
                self.get_logger().error(f'no ground truth from {missing}: not started')
                return False
            time.sleep(0.2)
        # RMF's fleet state must list every robot (the adapter is up and has
        # registered them); without it every order would fail at once
        w0 = time.monotonic()
        while rclpy.ok() and not all(r in self.fleet for r in self.robots):
            if time.monotonic() - w0 > 90.0:
                missing = [r for r in self.robots if r not in self.fleet]
                self.get_logger().error(f'no RMF fleet state for {missing}: not started')
                return False
            time.sleep(0.5)
        time.sleep(5.0)
        return True

    def state(self, rid):
        with self.lock:
            rec = self.tasks.get(self.booking.get(rid, ''))
            return None if rec is None else {**rec, 'seen': dict(rec['seen'])}

    def cancel(self, rid):
        with self.lock:
            bid = self.booking.get(rid)
        if bid:
            msg = ApiRequest()
            msg.request_id = f'cancel_{rid}'
            msg.json_msg = json.dumps({'type': 'cancel_task_request', 'task_id': bid})
            self.api.publish(msg)

    def record_fleet(self):
        with self.lock:
            now = self.now()
            for r, rs in self.fleet.items():
                self.fleet_log.append((now, r, rs.get('battery'), rs.get('status')))

    def robot_views(self, orders):
        """What my policy knows about each robot, from RMF's fleet state."""
        active = {}
        for o in orders:
            if o.get('assigned') and 'outcome' not in o:
                active[o['assigned']] = o
        with self.lock:
            fleet = {r: dict(v) for r, v in self.fleet.items()}
        views = []
        for r in self.robots:
            rs = fleet.get(r)
            if not rs or not rs.get('location'):
                continue
            x, y = rs['location']['x'], rs['location']['y']
            busy = active.get(r)
            job = None
            if busy:
                # picked up once RMF reports the robot within 1 m of the pick-up
                px, py = self.policy.g.xy[busy['pickup']]
                if math.hypot(x - px, y - py) < 1.0:
                    busy['picked'] = True
                job = {'pickup': busy['pickup'], 'dropoff': busy['dropoff'],
                       'picked': busy.get('picked', False)}
            free = busy is None and rs.get('status') not in ('charging', 'error', 'offline')
            views.append({'name': r, 'x': x, 'y': y,
                          'soc': rs.get('battery'), 'charger': self.chargers[r],
                          'free': free, 'zone': zone(busy['pickup']) if busy else None,
                          'job': job})
        return views

    def dispatch_mine(self, orders, waiting):
        # an order RMF refused goes back to the queue
        with self.lock:
            refused = set(self.refused)
        for o in orders:
            if o.get('request_id') in refused and 'outcome' not in o:
                self.get_logger().warn(f"{o['id']} refused for {o['assigned']}, re-queued")
                for k in ('request_id', 'assigned', 'assigned_at', 'picked'):
                    o.pop(k, None)
                o['refusals'] = o.get('refusals', 0) + 1
                waiting.append(o)
        if not waiting:
            return
        now = self.now()
        plan = self.policy.assign(self.robot_views(orders),
                                  [{**o, 'release_s': o['released_at']} for o in waiting], now)
        by_id = {o['id']: o for o in waiting}
        for oid, robot in plan:
            o = by_id[oid]
            o['request_id'], msg = patrol_request(robot, [o['pickup'], o['dropoff']],
                                                  f"{o['id']}_{uuid.uuid4().hex[:6]}")
            o['assigned'], o['assigned_at'] = robot, now
            waiting.remove(o)
            self.api.publish(msg)

    def run(self):
        if not self.wait_ready():
            return False
        orders = [dict(o) for o in self.sc['orders']]
        window, drain = float(self.sc['window_s']), float(self.sc['drain_s'])
        limit = float(self.sc['order_limit_s'])
        w0, t0 = time.monotonic(), self.now()
        pending = list(orders)
        waiting = []          # policy 'mine': released, not yet given to a robot
        last_assign = last_fleet_log = -1e9
        while rclpy.ok():
            t = self.now() - t0
            while pending and pending[0]['release_s'] <= t:
                o = pending.pop(0)
                o['released_at'] = self.now()
                if self.policy_name.startswith('mine'):
                    waiting.append(o)
                    continue
                o['request_id'], msg = dispatch_request([o['pickup'], o['dropoff']],
                                                        f"{o['id']}_{uuid.uuid4().hex[:6]}")
                self.api.publish(msg)
            if self.now() - last_fleet_log >= 1.0:
                last_fleet_log = self.now()
                self.record_fleet()
            if self.policy_name.startswith('mine') and self.now() - last_assign >= 1.0:
                last_assign = self.now()
                self.dispatch_mine(orders, waiting)
            open_ = []
            for o in orders:
                if 'released_at' not in o or 'outcome' in o:
                    continue
                if 'request_id' not in o:              # still in my queue
                    if self.now() - o['released_at'] > limit:
                        o['outcome'], o['finish_s'] = 'timeout', self.now()
                        waiting.remove(o)
                    else:
                        open_.append(o)
                    continue
                s = self.state(o['request_id'])
                if s and s['status'] in TERMINAL:
                    o['outcome'] = 'done' if s['status'] == 'completed' else s['status']
                    o['finish_s'] = s['seen'][s['status']]
                elif self.now() - o['released_at'] > limit:
                    o['outcome'], o['finish_s'] = 'timeout', self.now()
                    self.cancel(o['request_id'])
                else:
                    open_.append(o)
            if not pending and not open_:
                break
            if t > window + drain:
                for o in open_:
                    o['outcome'], o['finish_s'] = 'cut_off', self.now()
                    self.cancel(o.get('request_id'))
                break
            time.sleep(0.2)
        t1 = self.now()
        recs = []
        for o in orders:
            s = self.state(o.get('request_id', '')) or {'robot': o.get('assigned'),
                                                        'seen': {}}
            started = s['seen'].get('underway')
            outcome = o.get('outcome', 'not_released')
            if outcome in ('cut_off', 'timeout') and started is None:
                outcome += '_queued'          # never started (RMF's queue or mine)
            recs.append({'id': o['id'], 'pickup': o['pickup'], 'dropoff': o['dropoff'],
                         'release_s': o.get('released_at'), 'robot': s['robot'],
                         'start_s': started, 'finish_s': o.get('finish_s'),
                         'assigned_s': o.get('assigned_at'), 'refusals': o.get('refusals', 0),
                         'outcome': outcome})
        sim_s, wall_s = t1 - t0, time.monotonic() - w0
        with self.lock:
            truth = {r: list(v) for r, v in self.truth.items()}
            amcl = {r: list(v) for r, v in self.amcl.items()}
            fleet_log = list(self.fleet_log)
        with open(self.out + '_fleet.csv', 'w') as f:
            f.write('t,robot,battery,status\n')
            f.writelines(f'{t:.1f},{r},{b},{st}\n' for t, r, b, st in fleet_log)
        with open(self.out + '_amcl.csv', 'w') as f:
            f.write('robot,t,x,y,yaw\n')
            for r, tr in amcl.items():
                f.writelines(f'{r},{t:.2f},{x:.3f},{y:.3f},{a:.3f}\n' for t, x, y, a in tr)
        with open(self.out + '_tracks.csv', 'w') as f:
            f.write('robot,t,x,y,yaw\n')
            for r, tr in truth.items():
                f.writelines(f'{r},{t:.2f},{x:.3f},{y:.3f},{a:.3f}\n' for t, x, y, a in tr)
        json.dump({'scenario': self.sc.get('seed'), 'policy': self.policy_name,
                   'robots': self.robots, 't0': t0, 't1': t1,
                   'orders': recs, 'sim_s': sim_s, 'wall_s': wall_s,
                   'ws_errors': self.ws_errors,
                   'real_time_factor': sim_s / wall_s}, open(self.out + '.json', 'w'), indent=1)
        done = sum(r['outcome'] == 'done' for r in recs)
        self.get_logger().info(f'finished: {done}/{len(recs)} orders done, '
                               f'{sim_s:.0f} s sim, RTF {sim_s / wall_s:.2f}, '
                               f'{len(self.fleet)} robots in fleet state, '
                               f'{self.ws_errors} bad websocket messages')
        return True


def main():
    rclpy.init()
    node = Harness()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    ok = False
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 3)
