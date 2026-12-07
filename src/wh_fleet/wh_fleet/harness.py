"""v6 metrics harness: release a frozen order stream into Open-RMF and record
what happens.

Each order is sent at its release time as a *dispatch* request: a patrol over
[pickup, dropoff] with no robot named, so RMF's dispatcher picks the robot
(its default allocation: robots bid with their estimated finish time, the
earliest finish wins). v7 replaces that choice with my own policy.

Recorded per order: release, assigned robot, first time seen underway, finish
and outcome (from RMF's task state updates over the websocket). Also every
robot's true track (for distance, idle time, stuck robots, contacts).

    ros2 run wh_fleet harness --ros-args -p use_sim_time:=true \
        -p scenario:=<orders.yaml> -p robots:=6 -p out:=data/logs/v6_x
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
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_task_msgs.msg import ApiRequest, ApiResponse

from .tasks import QOS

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
            return
        with self.lock:
            self.booking[msg.request_id] = bid

    def ws_server(self):
        async def handler(ws, *_):
            async for raw in ws:
                try:
                    d = json.loads(raw)
                except ValueError:
                    continue
                if d.get('type') != 'task_state_update':
                    continue
                data = d.get('data', {})
                bid, st = data.get('booking', {}).get('id'), data.get('status')
                if not (bid and st):
                    continue
                robot = (data.get('assigned_to') or {}).get('name')
                with self.lock:
                    rec = self.tasks.setdefault(bid, {'status': None, 'robot': None,
                                                      'seen': {}})
                    rec['status'] = st
                    rec['robot'] = robot or rec['robot']
                    rec['seen'].setdefault(st, self.now())

        async def serve():
            async with websockets.serve(handler, 'localhost', self.port, max_size=None):
                await asyncio.Future()
        asyncio.run(serve())

    def wait_ready(self):
        self.get_logger().info(f'waiting for {self.robots}')
        while rclpy.ok() and not all(self.truth[r] for r in self.robots):
            time.sleep(0.2)
        time.sleep(10.0)          # let the fleet adapter register every robot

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

    def run(self):
        self.wait_ready()
        orders = [dict(o) for o in self.sc['orders']]
        window, drain = float(self.sc['window_s']), float(self.sc['drain_s'])
        limit = float(self.sc['order_limit_s'])
        w0, t0 = time.monotonic(), self.now()
        pending = list(orders)
        while rclpy.ok():
            t = self.now() - t0
            while pending and pending[0]['release_s'] <= t:
                o = pending.pop(0)
                o['request_id'], msg = dispatch_request([o['pickup'], o['dropoff']],
                                                        f"{o['id']}_{uuid.uuid4().hex[:6]}")
                o['released_at'] = self.now()
                self.api.publish(msg)
            open_ = []
            for o in orders:
                if 'released_at' not in o or 'outcome' in o:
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
                    self.cancel(o['request_id'])
                break
            time.sleep(0.2)
        t1 = self.now()
        recs = []
        for o in orders:
            s = self.state(o.get('request_id', '')) or {'robot': None, 'seen': {}}
            started = s['seen'].get('underway')
            outcome = o.get('outcome', 'not_released')
            if outcome in ('cut_off', 'timeout') and started is None:
                outcome += '_queued'          # never left RMF's queue
            recs.append({'id': o['id'], 'pickup': o['pickup'], 'dropoff': o['dropoff'],
                         'release_s': o.get('released_at'), 'robot': s['robot'],
                         'start_s': started, 'finish_s': o.get('finish_s'),
                         'outcome': outcome})
        sim_s, wall_s = t1 - t0, time.monotonic() - w0
        with self.lock:
            truth = {r: list(v) for r, v in self.truth.items()}
            amcl = {r: list(v) for r, v in self.amcl.items()}
        with open(self.out + '_amcl.csv', 'w') as f:
            f.write('robot,t,x,y,yaw\n')
            for r, tr in amcl.items():
                f.writelines(f'{r},{t:.2f},{x:.3f},{y:.3f},{a:.3f}\n' for t, x, y, a in tr)
        with open(self.out + '_tracks.csv', 'w') as f:
            f.write('robot,t,x,y,yaw\n')
            for r, tr in truth.items():
                f.writelines(f'{r},{t:.2f},{x:.3f},{y:.3f},{a:.3f}\n' for t, x, y, a in tr)
        json.dump({'scenario': self.sc.get('seed'), 'robots': self.robots, 't0': t0, 't1': t1,
                   'orders': recs, 'sim_s': sim_s, 'wall_s': wall_s,
                   'real_time_factor': sim_s / wall_s}, open(self.out + '.json', 'w'), indent=1)
        done = sum(r['outcome'] == 'done' for r in recs)
        self.get_logger().info(f'finished: {done}/{len(recs)} orders done, '
                               f'{sim_s:.0f} s sim, RTF {sim_s / wall_s:.2f}')


def main():
    rclpy.init()
    node = Harness()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
