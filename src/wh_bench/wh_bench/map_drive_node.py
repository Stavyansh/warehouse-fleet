"""Drive the mapping route once while slam_toolbox builds the map.

Steering uses the simulator's true pose: this node is a data-collection tool,
not robot autonomy. slam_toolbox itself only sees the lidar and wheel odometry.

    ros2 run wh_bench map_drive --ros-args -p use_sim_time:=true
"""
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .geometry import yaw_from_quat
from .layout import MAPPING_ROUTE
from .loop_drive import LoopFollower


class MapDrive(Node):
    def __init__(self):
        super().__init__('map_drive')
        speed = self.declare_parameter('speed', 0.5).value
        self.follower = LoopFollower(MAPPING_ROUTE, v_max=speed, w_max=0.8)
        self.pose = None
        self.cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_timer(0.05, self.tick)
        self.finished = False
        self.last_wp = -1

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def tick(self):
        if self.pose is None or self.finished:
            return
        v, w = self.follower.step(self.pose)
        if self.follower.i != self.last_wp:
            self.last_wp = self.follower.i
            self.get_logger().info(f'waypoint {self.follower.i}/{len(MAPPING_ROUTE)}')
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.cmd.publish(msg)
        self.finished = self.follower.done


def main():
    rclpy.init()
    node = MapDrive()
    while rclpy.ok() and not node.finished:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
