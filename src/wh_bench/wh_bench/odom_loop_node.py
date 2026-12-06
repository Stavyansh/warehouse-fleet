"""v1 test: drive a fixed loop on wheel odometry, score it against Gazebo truth.

Thin ROS wrapper around loop_drive.LoopFollower and odom_metrics.odom_errors.
Writes a CSV of every sample and a one-line summary.

    ros2 run wh_bench odom_loop --ros-args -p laps:=3 -p out:=data/logs/v1_run1
"""
import csv
import json
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .geometry import yaw_from_quat
from .loop_drive import LoopFollower, loop_in_odom
from .odom_metrics import odom_errors


def pose_of(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return t, p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w)


class OdomLoop(Node):
    def __init__(self):
        super().__init__('odom_loop')
        self.laps = self.declare_parameter('laps', 3).value
        self.speed = self.declare_parameter('speed', 0.8).value
        self.out = self.declare_parameter('out', 'data/logs/v1_odom_loop').value
        self.odom, self.truth = [], []
        self.follower = LoopFollower(loop_in_odom(laps=self.laps), v_max=self.speed)
        self.cmd = self.create_publisher(TwistStamped, 'diff_drive_controller/cmd_vel', 10)
        self.create_subscription(Odometry, 'diff_drive_controller/odom',
                                 lambda m: self.odom.append(pose_of(m)), 50)
        self.create_subscription(Odometry, 'ground_truth',
                                 lambda m: self.truth.append(pose_of(m)), 50)
        self.timer = self.create_timer(0.05, self.tick)
        self.started = None
        self.finished = False

    def tick(self):
        if not self.odom or not self.truth:
            return
        if self.started is None:
            self.started = (time.monotonic(), self.odom[-1][0])
            self.odom.clear()
            self.truth.clear()
            self.get_logger().info(f'driving {self.laps} laps')
            return
        v, w = self.follower.step(self.odom[-1][1:])
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.cmd.publish(msg)
        if self.follower.done:
            self.finish()

    def finish(self):
        self.timer.cancel()
        wall = time.monotonic() - self.started[0]
        sim = self.odom[-1][0] - self.started[1]
        r = odom_errors(self.odom, self.truth)
        pos_err, yaw_err = r.pop('pos_err'), r.pop('yaw_err')
        r.update(laps=self.laps, speed=self.speed, sim_s=sim, wall_s=wall,
                 real_time_factor=sim / wall)
        with open(self.out + '.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['source', 't', 'x', 'y', 'yaw'])
            w.writerows(('odom', *s) for s in self.odom)
            w.writerows(('truth', *s) for s in self.truth)
        with open(self.out + '.json', 'w') as f:
            json.dump(r, f, indent=1)
        self.get_logger().info(json.dumps(r))
        self.finished = True


def main():
    rclpy.init()
    node = OdomLoop()
    node.set_parameters([rclpy.Parameter('use_sim_time', value=True)])
    while rclpy.ok() and not node.finished:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
