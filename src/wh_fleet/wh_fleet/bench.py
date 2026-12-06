"""v5 benchmark: the same task lists, run with Open-RMF or with plain Nav2.

A scenario is a list of rounds. In a round each robot works through its own
list of places, in order; the round ends when every robot is done or the round
time limit passes. The next round starts after that (a barrier), which lets
the head-on test put two robots in place before releasing them together.

    mode nav2: each place is sent straight to the robot's Nav2 (NavigateToPose),
               one after another. Robots do not know about each other except
               as obstacles in their lidar (= v4).
    mode rmf:  each place is a patrol task for that robot, sent to Open-RMF,
               which plans along the nav graph and books lanes in its traffic
               schedule. Completion is read from RMF's task state updates.

Records: per task release/finish time and outcome; true tracks of every robot
(for robot-robot gaps, see wh_bench.fleet_metrics).

    ros2 run wh_fleet bench --ros-args -p use_sim_time:=true -p mode:=rmf \
        -p scenario:=<scenario.yaml> -p out:=data/logs/v5_x
"""
import asyncio
import json
import math
import threading
import time

import rclpy
import websockets
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rmf_task_msgs.msg import ApiRequest, ApiResponse

from .graph import VERTICES
from .tasks import QOS, patrol_request


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Bench(Node):
    def __init__(self):
        super().__init__('wh_bench_v5')
        self.mode = self.declare_parameter('mode', 'rmf').value
        scen = yaml.safe_load(open(self.declare_parameter('scenario', '').value))
        self.rounds = scen['rounds']
        self.round_limit = float(scen.get('round_limit_s', 600.0))
        self.task_limit = float(scen.get('task_limit_s', 180.0))
        self.out = self.declare_parameter('out', 'data/logs/v5').value
        self.port = self.declare_parameter('ws_port', 7878).value
        robots = sorted({r for rnd in self.rounds for r in rnd},
                        key=lambda s: int(s[5:]))
        self.robots = robots
        group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.truth = {r: [] for r in robots}
        for r in robots:
            self.create_subscription(Odometry, f'/{r}/ground_truth',
                                     lambda m, r=r: self.on_truth(r, m), 50,
                                     callback_group=group)
        self.nav = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose',
                                    callback_group=group) for r in robots}
        self.api = self.create_publisher(ApiRequest, '/task_api_requests', QOS)
        self.create_subscription(ApiResponse, '/task_api_responses', self.on_response, 50,
                                 callback_group=group)
        self.booking = {}       # our request id -> RMF booking id
        self.status = {}        # RMF booking id -> (status, sim time first seen)
        if self.mode == 'rmf':
            threading.Thread(target=self.ws_server, daemon=True).start()

    # --- inputs ----------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, r, m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            tr = self.truth[r]
            if not tr or t - tr[-1][0] >= 0.1:
                tr.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

    def on_response(self, msg):
        try:
            d = json.loads(msg.json_msg)
            bid = d['state']['booking']['id']
        except (ValueError, KeyError, TypeError):
            self.get_logger().warn(f'task request {msg.request_id} refused: {msg.json_msg}')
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
                if bid and st:
                    with self.lock:
                        if self.status.get(bid, (None,))[0] != st:
                            self.status[bid] = (st, self.now())

        async def serve():
            async with websockets.serve(handler, 'localhost', self.port, max_size=None):
                await asyncio.Future()
        asyncio.run(serve())

    # --- running tasks ----------------------------------------------------------
    def wait_ready(self):
        self.get_logger().info(f'mode {self.mode}: waiting for robots {self.robots}')
        for r in self.robots:
            self.nav[r].wait_for_server()
        while rclpy.ok() and not all(self.truth[r] for r in self.robots):
            time.sleep(0.2)
        time.sleep(3.0 if self.mode == 'nav2' else 10.0)   # RMF: let robots register

    def run_nav2(self, r, place, deadline):
        x, y, _ = VERTICES[place]
        with self.lock:
            _, cx, cy, _ = self.truth[r][-1]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        yaw = math.atan2(y - cy, x - cx)     # arrive facing the travel direction
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = \
            math.sin(yaw / 2), math.cos(yaw / 2)
        done = threading.Event()
        result = {}

        def on_result(f):
            result['status'] = f.result().status
            done.set()

        def on_accept(f):
            h = f.result()
            result['handle'] = h
            if not h.accepted:
                result['status'] = GoalStatus.STATUS_ABORTED
                done.set()
                return
            h.get_result_async().add_done_callback(on_result)
        self.nav[r].send_goal_async(goal).add_done_callback(on_accept)
        while not done.is_set() and self.now() < deadline:
            time.sleep(0.05)
        if not done.is_set():
            if 'handle' in result:
                result['handle'].cancel_goal_async()
            return 'timeout'
        return 'done' if result['status'] == GoalStatus.STATUS_SUCCEEDED else 'failed'

    def run_robot(self, r, tasks, t_round, records):
        for k, item in enumerate(tasks):
            place, delay = (item, 0.0) if isinstance(item, str) else (item[0], item[1])
            release = t_round + delay if k == 0 else self.now()
            while self.now() < release:
                time.sleep(0.05)
            deadline = min(self.now() + self.task_limit, t_round + self.round_limit)
            rec = {'robot': r, 'place': place, 'release_s': self.now()}
            if self.mode == 'nav2':
                rec['outcome'] = self.run_nav2(r, place, deadline)
                rec['finish_s'] = self.now()
                records.append(rec)
                continue
            rid, msg = patrol_request(r, [place])
            rec['request_id'] = rid
            self.api.publish(msg)
            records.append(rec)
            # RMF queues the robot's tasks itself: wait for this one to end
            # before releasing the next, so both modes see the same order.
            while self.now() < deadline:
                with self.lock:
                    st = self.status.get(self.booking.get(rid, ''), (None, None))
                if st[0] in ('completed', 'failed', 'canceled', 'killed'):
                    break
                time.sleep(0.1)
            if st[0] == 'completed':
                rec['outcome'], rec['finish_s'] = 'done', st[1]
            elif st[0] in ('failed', 'canceled', 'killed'):
                rec['outcome'], rec['finish_s'] = st[0], self.now()
            else:
                rec['outcome'], rec['finish_s'] = 'timeout', self.now()
                self.cancel(rid)

    def cancel(self, rid):
        with self.lock:
            bid = self.booking.get(rid)
        if not bid:
            return
        msg = ApiRequest()
        msg.request_id = f'cancel_{rid}'
        msg.json_msg = json.dumps({'type': 'cancel_task_request', 'task_id': bid})
        self.api.publish(msg)

    def run(self):
        self.wait_ready()
        w0, s0 = time.monotonic(), self.now()
        records, rounds = [], []
        for i, rnd in enumerate(self.rounds):
            t_round = self.now()
            threads = [threading.Thread(target=self.run_robot,
                                        args=(r, tasks, t_round, records))
                       for r, tasks in rnd.items()]
            for th in threads:
                th.start()
            for th in threads:
                th.join()
            for rec in records:
                rec.setdefault('round', i)
            rounds.append({'round': i, 'start_s': t_round, 'end_s': self.now()})
            ok = sum(1 for x in records if x['round'] == i and x['outcome'] == 'done')
            self.get_logger().info(f'round {i + 1}/{len(self.rounds)}: '
                                   f'{ok}/{sum(len(t) for t in rnd.values())} done, '
                                   f'{self.now() - t_round:.1f} s')
        sim_s, wall_s = self.now() - s0, time.monotonic() - w0
        with self.lock:
            truth = {r: list(v) for r, v in self.truth.items()}
        with open(self.out + '_tracks.csv', 'w') as f:
            f.write('robot,t,x,y,yaw\n')
            for r, tr in truth.items():
                f.writelines(f'{r},{t:.2f},{x:.3f},{y:.3f},{a:.3f}\n' for t, x, y, a in tr)
        json.dump({'mode': self.mode, 'robots': self.robots, 'rounds': rounds,
                   'tasks': records, 'sim_s': sim_s, 'wall_s': wall_s,
                   'real_time_factor': sim_s / wall_s},
                  open(self.out + '.json', 'w'), indent=1)
        done = sum(1 for x in records if x['outcome'] == 'done')
        self.get_logger().info(f'finished: {done}/{len(records)} tasks done, '
                               f'{sim_s:.0f} s sim, RTF {sim_s / wall_s:.2f}')


def main():
    rclpy.init()
    node = Bench()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
