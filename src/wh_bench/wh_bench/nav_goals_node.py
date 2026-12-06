"""v2/v3 test: send N seeded random goals to Nav2, one after another.

Per goal: success, time, true path length, final distance to goal.
Throughout: localisation error = Nav2's map->base_footprint pose vs Gazebo
truth (the map frame equals world coordinates, see make_map.sh).

    ros2 run wh_bench nav_goals --ros-args -p use_sim_time:=true -p seed:=1 \
        -p layout:=src/wh_world/config/layout.yaml -p out:=data/logs/v2_seed1
"""
import json
import math
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .geometry import yaw_from_quat
from .layout import Layout
from .nav_metrics import (loc_errors, min_footprint_clearance, path_length, smoothness,
                          summarise)


class NavGoals(Node):
    def __init__(self):
        super().__init__('nav_goals')
        self.n = self.declare_parameter('goals', 20).value
        self.seed = self.declare_parameter('seed', 1).value
        self.timeout = self.declare_parameter('timeout', 120.0).value
        self.out = self.declare_parameter('out', 'data/logs/nav_goals').value
        layout = self.declare_parameter('layout', 'src/wh_world/config/layout.yaml').value
        self.layout = Layout.load(layout)
        self.goals = self.layout.sample_goals(self.n, self.seed)
        self.tracks = []
        # Tuning aid: run only these goal numbers (0-based), each started from
        # the previous goal's pose by teleport. Empty = normal full run.
        self.subset = list(self.declare_parameter('subset', [-1]).value)
        self.subset = [i for i in self.subset if i >= 0]
        self.truth, self.est = [], []
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 50)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_timer(0.1, self.sample_tf)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.robot = self.declare_parameter('robot_name', 'amr').value
        self.world = self.declare_parameter('world', 'warehouse').value
        self.initpose = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.truth.append((t, p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w)))

    def sample_tf(self):
        try:
            tr = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return
        t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        if self.est and t <= self.est[-1][0]:
            return
        v, q = tr.transform.translation, tr.transform.rotation
        self.est.append((t, v.x, v.y, yaw_from_quat(q.x, q.y, q.z, q.w)))

    def spin_until(self, fut, timeout_s):
        end = self.now_s() + timeout_s
        while rclpy.ok() and not fut.done() and self.now_s() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()

    def wait_ready(self):
        self.get_logger().info('waiting for Nav2 and localisation')
        # Nav2's action server exists before Nav2 is active; ask the lifecycle
        # manager instead.
        active = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        while rclpy.ok():
            if active.wait_for_service(timeout_sec=1.0):
                fut = active.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
                if fut.done() and fut.result().success:
                    break
            rclpy.spin_once(self, timeout_sec=0.5)
        self.nav.wait_for_server()
        while rclpy.ok() and not (self.est and self.truth and self.now_s() > 0):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Nav2 active')

    def run_goal(self, i, g):
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = g[0], g[1]
        msg.pose.pose.orientation.z = math.sin(g[2] / 2)
        msg.pose.pose.orientation.w = math.cos(g[2] / 2)
        start = self.truth[-1]
        t0 = self.now_s()
        n_truth, n_est = len(self.truth), len(self.est)
        send = self.nav.send_goal_async(msg)
        self.spin_until(send, 10.0)
        handle = send.result() if send.done() else None
        status = None
        if handle is not None and handle.accepted:
            res = handle.get_result_async()
            if self.spin_until(res, self.timeout):
                status = res.result().status
            else:
                cancel = handle.cancel_goal_async()
                self.spin_until(cancel, 5.0)
        t1 = self.now_s()
        # Let the robot settle so the final pose is read at rest.
        end = t1 + 0.5
        while self.now_s() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        truth = self.truth[n_truth:]
        est = self.est[n_est:]
        final = self.truth[-1]
        final_err = math.hypot(final[1] - g[0], final[2] - g[1])
        pos, yaw = loc_errors(est, truth)
        ang_acc, turn = smoothness(truth)
        self.tracks += [(i, *s) for s in truth[::5]]
        r = {
            'i': i, 'goal': g, 'status': status,
            'success': status == GoalStatus.STATUS_SUCCEEDED and final_err < 0.5,
            'time_s': t1 - t0, 'path_m': path_length(truth),
            'straight_m': math.hypot(g[0] - start[1], g[1] - start[2]),
            'final_err_m': final_err, 'loc_pos': pos,
            'loc_mean_m': float(pos.mean()) if len(pos) else float('nan'),
            'loc_max_m': float(pos.max()) if len(pos) else float('nan'),
            'loc_yaw_max_deg': math.degrees(float(yaw.max())) if len(yaw) else float('nan'),
            'min_clear_m': min_footprint_clearance(self.layout, truth),
            'ang_acc_rms': ang_acc, 'turn_deg_per_m': turn,
        }
        self.get_logger().info(
            f"goal {i + 1}/{len(self.goals)} ({g[0]:.1f}, {g[1]:.1f}): "
            f"{'ok' if r['success'] else 'FAIL'} status={status} "
            f"{r['time_s']:.1f}s {r['path_m']:.1f}m final_err={final_err:.2f} "
            f"loc_max={r['loc_max_m']:.2f} clear={r['min_clear_m']:.2f}")
        if not r['success']:
            r['reset'] = self.reset_to(g)
        return r

    def reset_to(self, g):
        """After a failure: put the robot on the goal pose and re-seed AMCL there,
        so the next goal starts where it would have after a success."""
        x, y, yaw = g
        req = (f'name: "{self.robot}", position: {{x: {x}, y: {y}, z: 0.02}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        ok = subprocess.run(
            ['gz', 'service', '-s', f'/world/{self.world}/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '3000', '--req', req],
            capture_output=True, text=True).stdout.strip() == 'data: true'
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.03
        self.initpose.publish(msg)
        end = self.now_s() + 3.0
        while self.now_s() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().warn(f'reset robot to ({x:.1f}, {y:.1f}) (teleport ok={ok})')
        return ok

    def run(self):
        self.wait_ready()
        sim0 = self.get_clock().now()
        w0 = time.monotonic()
        if self.subset:
            results = []
            for i in self.subset:
                prev = self.goals[i - 1] if i > 0 else (4.0, 7.5, 0.0)
                self.reset_to(prev)
                results.append(self.run_goal(i, self.goals[i]))
        else:
            results = [self.run_goal(i, g) for i, g in enumerate(self.goals)]
        sim_s = (self.get_clock().now() - sim0).nanoseconds * 1e-9
        summary = summarise(results)
        summary.update(seed=self.seed, sim_s=sim_s, wall_s=time.monotonic() - w0)
        summary['real_time_factor'] = summary['sim_s'] / summary['wall_s']
        for r in results:
            r.pop('loc_pos')
        with open(self.out + '_tracks.csv', 'w') as f:
            f.write('goal,t,x,y,yaw\n')
            f.writelines(','.join(f'{v:.3f}' if isinstance(v, float) else str(v) for v in row)
                         + '\n' for row in self.tracks)
        with open(self.out + '.json', 'w') as f:
            json.dump({'summary': summary, 'goals': results}, f, indent=1)
        self.get_logger().info(json.dumps(summary))


def main():
    rclpy.init()
    node = NavGoals()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

