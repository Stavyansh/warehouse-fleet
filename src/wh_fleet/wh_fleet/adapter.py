"""Open-RMF fleet adapter for the warehouse AMRs (EasyFullControl, Python).

RMF decides *where* each robot goes next (waypoint by waypoint along the nav
graph) and *when* (it books floor space in the traffic schedule and holds a
robot back if another has booked the lane). This adapter is the bridge:

    RMF  --navigate(destination)-->  adapter  --NavigateToPose-->  robot<k> Nav2
    RMF  <--update(position)-------  adapter  <--TF map->base_footprint--  robot<k>

Each robot runs in its own namespace with its own TF tree (see v4), so the
adapter keeps one TF buffer per robot, filled from robot<k>/tf.

Structure follows rmf_demos_fleet_adapter (Apache-2.0); the robot side talks to
Nav2 directly instead of an HTTP fleet manager.

    ros2 run wh_fleet fleet_adapter --ros-args -p use_sim_time:=true \
        -p config:=<fleet.yaml> -p nav_graph:=<nav_graph.yaml> -p robots:=6
"""
import json
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

import rmf_adapter
import rmf_adapter.easy_full_control as rmf_easy
from rmf_adapter import Adapter

LEVEL = 'L1'
RETRIES = 3          # Nav2 attempts per RMF navigate command before giving up


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Robot:
    """One AMR: its TF buffer, its Nav2 action client and the current RMF command."""

    def __init__(self, node, name, config, fleet_handle, log):
        self.node, self.name, self.config, self.fleet = node, name, config, fleet_handle
        self.log = log
        self.tf = Buffer()
        group = ReentrantCallbackGroup()
        node.create_subscription(TFMessage, f'/{name}/tf', self.on_tf, 50,
                                 callback_group=group)
        node.create_subscription(TFMessage, f'/{name}/tf_static', self.on_tf_static,
                                 QoSProfile(depth=10,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=group)
        self.nav = ActionClient(node, NavigateToPose, f'/{name}/navigate_to_pose',
                                callback_group=group)
        self.lock = threading.Lock()
        self.handle = None          # RMF's handle for this robot, once added
        self.execution = None       # RMF command being carried out
        self.goal = None            # Nav2 goal handle for it
        self.cmd = 0                # bumps on every new command; stale results are ignored

    # --- state -----------------------------------------------------------------
    def on_tf(self, msg):
        for t in msg.transforms:
            self.tf.set_transform(t, 'tf')

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf.set_transform_static(t, 'tf_static')

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        p, q = t.transform.translation, t.transform.rotation
        return [p.x, p.y, yaw_of(q)]

    def update(self):
        pose = self.pose()
        if pose is None:
            return
        state = rmf_easy.RobotState(LEVEL, pose, 1.0)   # battery: not modelled until v7
        if self.handle is None:
            self.handle = self.fleet.add_robot(self.name, state, self.config,
                                               self.callbacks())
            self.log('robot_added', self.name, pose=pose)
            return
        with self.lock:
            activity = self.execution.identifier if self.execution else None
        self.handle.update(state, activity)

    # --- commands from RMF -----------------------------------------------------
    def callbacks(self):
        return rmf_easy.RobotCallbacks(
            lambda dest, execution: self.navigate(dest, execution),
            lambda activity: self.stop(activity),
            lambda category, description, execution: execution.finished())

    def navigate(self, dest, execution):
        x, y = dest.xy
        with self.lock:
            self.cmd += 1
            cmd = self.cmd
            self.execution = execution
        self.log('navigate', self.name, cmd=cmd, x=x, y=y, yaw=dest.yaw,
                 waypoint=dest.graph_index)
        self.send(cmd, x, y, dest.yaw, attempt=1)

    def send(self, cmd, x, y, yaw, attempt):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.log('nav2_unavailable', self.name, cmd=cmd)
            return
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_accept(f, cmd, x, y, yaw, attempt))

    def on_accept(self, fut, cmd, x, y, yaw, attempt):
        handle = fut.result()
        with self.lock:
            if cmd != self.cmd:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            self.goal = handle
        if not handle.accepted:
            self.on_result(cmd, x, y, yaw, attempt, GoalStatus.STATUS_ABORTED)
            return
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(cmd, x, y, yaw, attempt, f.result().status))

    def on_result(self, cmd, x, y, yaw, attempt, status):
        with self.lock:
            if cmd != self.cmd or self.execution is None:
                return
            if status == GoalStatus.STATUS_SUCCEEDED:
                execution, self.execution, self.goal = self.execution, None, None
            else:
                execution = None
        if execution is not None:
            self.log('arrived', self.name, cmd=cmd)
            execution.finished()
            return
        self.log('nav2_failed', self.name, cmd=cmd, status=status, attempt=attempt)
        if attempt < RETRIES:
            threading.Timer(1.0, self.send, (cmd, x, y, yaw, attempt + 1)).start()
        # After the last attempt the command stays open: RMF sees the robot
        # not progressing and its delay grows, which the benchmark counts.

    def stop(self, activity):
        with self.lock:
            if self.execution is None or not self.execution.identifier.is_same(activity):
                return
            self.execution = None
            self.cmd += 1
            goal, self.goal = self.goal, None
        self.log('stop', self.name)
        if goal is not None:
            goal.cancel_goal_async()


class FleetAdapter(Node):
    def __init__(self):
        super().__init__('wh_fleet_adapter')
        config = self.declare_parameter('config', '').value
        nav_graph = self.declare_parameter('nav_graph', '').value
        n_robots = self.declare_parameter('robots', 6).value
        server_uri = self.declare_parameter('server_uri', '').value
        self.log_path = self.declare_parameter('event_log', '').value
        self.log_lock = threading.Lock()

        fleet_config = rmf_easy.FleetConfiguration.from_config_files(config, nav_graph)
        assert fleet_config, f'failed to parse {config} / {nav_graph}'
        # Robots start within ~0.1 m of a waypoint (AMCL noise); the default
        # waypoint merge distance is 1 mm.
        fleet_config.default_max_merge_waypoint_distance = 0.3
        fleet_config.server_uri = server_uri or None

        self.adapter = Adapter.make('wh_amr_fleet_adapter')
        assert self.adapter, 'could not start the RMF adapter (is rmf_traffic_schedule running?)'
        if self.get_parameter('use_sim_time').value:
            self.adapter.node.use_sim_time()
        self.adapter.start()
        time.sleep(1.0)
        self.fleet = self.adapter.add_easy_fleet(fleet_config)

        names = sorted(fleet_config.known_robots, key=lambda s: int(s[5:]))[:n_robots]
        self.robots = [Robot(self, n, fleet_config.get_known_robot_configuration(n),
                             self.fleet, self.log) for n in names]
        self.get_logger().info(f'fleet wh_amr with {names}')
        threading.Thread(target=self.update_loop, daemon=True).start()

    def log(self, event, robot, **kw):
        rec = {'t': self.get_clock().now().nanoseconds * 1e-9, 'event': event,
               'robot': robot, **kw}
        self.get_logger().info(json.dumps(rec))
        if self.log_path:
            with self.log_lock, open(self.log_path, 'a') as f:
                f.write(json.dumps(rec) + '\n')

    def update_loop(self):
        while rclpy.ok():
            for r in self.robots:
                try:
                    r.update()
                except Exception as e:   # one robot's error must not stop the others
                    self.get_logger().error(f'{r.name} update failed: {e}')
            time.sleep(0.1)


def main():
    rclpy.init()
    rmf_adapter.init_rclcpp()
    node = FleetAdapter()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
