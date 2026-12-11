"""Drive the simulated people (v10): one Walker per person, 10 Hz.

Reads each person's and each robot's true pose (Gazebo, for simulating people
only; robots never see these topics), publishes /model/person_<i>/cmd_vel and
logs every person's track to <out>_people.csv (t, person, x, y, yaw) and a
summary to <out>_people.json at exit.

    ros2 run wh_fleet people --ros-args -p count:=5 -p seed:=1 -p robots:=6 -p out:=data/logs/x
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .people_walk import Walker, start_vertices


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class People(Node):
    def __init__(self):
        super().__init__('people')
        self.count = self.declare_parameter('count', 0).value
        seed = self.declare_parameter('seed', 1).value
        n_robots = self.declare_parameter('robots', 6).value
        self.out = self.declare_parameter('out', 'people').value
        starts = start_vertices(self.count, seed)
        self.names = [f'person_{i}' for i in range(1, self.count + 1)]
        self.walkers = {n: Walker(s, seed * 1000 + i)
                        for i, (n, s) in enumerate(zip(self.names, starts), 1)}
        self.pose = {}
        self.robots = {}
        self.pubs = {n: self.create_publisher(Twist, f'/model/{n}/cmd_vel', 10)
                     for n in self.names}
        for n in self.names:
            self.create_subscription(Odometry, f'/model/{n}/odometry',
                                     lambda m, n=n: self.on_pose(self.pose, n, m), 10)
        for k in range(1, n_robots + 1):
            r = f'robot{k}'
            self.create_subscription(Odometry, f'/{r}/ground_truth',
                                     lambda m, r=r: self.on_pose(self.robots, r, m), 10)
        self.csv = open(self.out + '_people.csv', 'w')
        self.csv.write('person,t,x,y,yaw\n')
        self.ticks = 0
        self.create_timer(0.1, self.tick)

    def on_pose(self, store, name, m):
        p = m.pose.pose
        store[name] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        robots = [(x, y) for x, y, _ in self.robots.values()]
        for n, wk in self.walkers.items():
            if n not in self.pose:
                continue
            x, y, yaw = self.pose[n]
            v, w = wk.step(0.1, x, y, yaw, robots)
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
            self.pubs[n].publish(msg)
            self.csv.write(f'{n},{t:.2f},{x:.3f},{y:.3f},{yaw:.3f}\n')
        self.ticks += 1
        if self.ticks % 50 == 0:
            self.csv.flush()

    def close(self):
        self.csv.close()
        summary = {n: {'yields': w.yields, 'give_ups': w.give_ups}
                   for n, w in self.walkers.items()}
        with open(self.out + '_people.json', 'w') as f:
            json.dump({'count': self.count, 'people': summary}, f, indent=1)
        try:                    # stop them, if ROS is still up
            for p in self.pubs.values():
                p.publish(Twist())
        except Exception:
            pass


def main():
    rclpy.init()
    node = People()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
