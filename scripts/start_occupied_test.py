#!/usr/bin/env python3
"""Reproduce the v7 "Start occupied" wedge on one robot and see if Nav2 gets out.

Puts robot1 where robots got stuck in the v7 dev runs: next to the north end
of the narrow passage's east wall, facing south (true pose 25.6, 5.2). The
saved map has that wall ~0.2 m east of the real one, so in Nav2's global
costmap the robot's centre is inside the wall's inscribed zone. Then asks Nav2
to drive through the passage to (24.72, 1.5).

    ros2 launch wh_nav fleet.launch.py robots:=1 gui:=false params:=nav2_v7.yaml
    python3 scripts/start_occupied_test.py <out.txt> [label]

Prints and appends one line: label, Nav2 result, time, and how far the robot
moved (from Gazebo truth). Run once with nav2_v6.yaml and once with nav2_v7.yaml.
"""
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

ROBOT = 'robot1'
START = (25.6, 5.2, -1.55)        # true pose (Gazebo), as in the stuck runs
GOAL = (24.72, 1.5, -1.5708)      # passage_s
LIMIT_S = 150.0
STATUS = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class Test(Node):
    def __init__(self):
        super().__init__('start_occupied_test')
        self.truth = []
        self.create_subscription(Odometry, f'/{ROBOT}/ground_truth', self.on_truth, 10)
        self.initpose = self.create_publisher(PoseWithCovarianceStamped,
                                              f'/{ROBOT}/initialpose', 1)
        self.nav = ActionClient(self, NavigateToPose, f'/{ROBOT}/navigate_to_pose')

    def on_truth(self, m):
        p = m.pose.pose.position
        self.truth.append((time.monotonic(), p.x, p.y))

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def place(self):
        x, y, yaw = START
        qz, qw = quat(yaw)
        req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.02}}, '
               f'orientation: {{z: {qz}, w: {qw}}}')
        out = subprocess.run(['gz', 'service', '-s', '/world/warehouse/set_pose',
                              '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                              '--timeout', '3000', '--req', req],
                             capture_output=True, text=True).stdout.strip()
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.01
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initpose.publish(msg)
            self.spin_for(1.0)
        self.spin_for(3.0)
        return out == 'data: true'

    def run(self):
        while not self.truth:
            self.spin_for(0.5)
        if not self.nav.wait_for_server(timeout_sec=120.0):
            return 'no nav2', 0.0, 0.0, 0.0
        placed = self.place()
        x0, y0 = self.truth[-1][1:]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL[0], GOAL[1]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = quat(GOAL[2])
        t0 = time.monotonic()
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            return 'rejected', 0.0, 0.0, 0.0
        res = handle.get_result_async()
        while not res.done() and time.monotonic() - t0 < LIMIT_S:
            rclpy.spin_once(self, timeout_sec=0.1)
        status = STATUS.get(res.result().status, str(res.result().status)) if res.done() \
            else f'still running after {LIMIT_S:.0f} s'
        dt = time.monotonic() - t0
        x1, y1 = self.truth[-1][1:]
        moved = max(math.hypot(x - x0, y - y0) for t, x, y in self.truth if t >= t0)
        left = math.hypot(x1 - GOAL[0], y1 - GOAL[1])
        if not placed:
            status += ' (teleport failed)'
        return status, dt, moved, left


def main():
    out = sys.argv[1]
    label = sys.argv[2] if len(sys.argv) > 2 else ''
    rclpy.init()
    node = Test()
    status, dt, moved, left = node.run()
    line = (f'{label}: {status} after {dt:.0f} s; moved up to {moved:.2f} m from the start; '
            f'{left:.2f} m from the goal at the end')
    print(line)
    with open(out, 'a') as f:
        f.write(line + '\n')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
