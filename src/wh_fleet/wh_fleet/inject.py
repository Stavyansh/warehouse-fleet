"""Failure injection for the v8 tests (driven by the harness).

Three failures, each made the way it would look to the robot:

    drive    the robot's wheel controller is switched off (ros2_control),
             as if its motor driver had faulted or someone had pressed its
             emergency stop. Its odometry stops too. After `duration_s` the
             controller is switched back on (the fault clears by itself).
    kidnap   the robot is moved in Gazebo to another place at least
             `min_jump_m` away (a "kidnapped robot"). AMCL is not told.
    battery  the robot's simulated battery drops to `soc` (a cell fault).

Which robot fails is decided when the failure is due: a robot that is on
an order at that moment, picked at random with the scenario's seed.
"""
import json
import math
import subprocess
import time

from controller_manager_msgs.srv import SwitchController
from std_msgs.msg import String

WORLD = 'warehouse'
DRIVE_CONTROLLER = 'diff_drive_controller'


def kidnap_target(rng, points, here, others, min_jump=8.0, clear=2.0, jitter=0.2):
    """A pose to move a robot at `here` (x, y) to: near one of `points` (free
    places, e.g. nav graph waypoints), at least `min_jump` from `here` and
    `clear` from every other robot, with a random heading. None if none fits."""
    ok = [p for p in points
          if math.dist(p, here) >= min_jump and all(math.dist(p, o) >= clear for o in others)]
    if not ok:
        return None
    x, y = rng.choice(sorted(ok))
    return (x + rng.uniform(-jitter, jitter), y + rng.uniform(-jitter, jitter),
            rng.uniform(-math.pi, math.pi))


class Injector:
    def __init__(self, node, robots, group=None):
        self.node = node
        self.switch = {r: node.create_client(SwitchController,
                                             f'/{r}/controller_manager/switch_controller',
                                             callback_group=group)
                       for r in robots}
        self.inject_pub = node.create_publisher(String, '/wh_fleet/inject', 10)

    def drive(self, robot, on):
        """Switch the robot's wheel controller on or off. True if it worked."""
        req = SwitchController.Request()
        (req.activate_controllers if on else req.deactivate_controllers).append(DRIVE_CONTROLLER)
        req.strictness = SwitchController.Request.STRICT
        cli = self.switch[robot]
        if not cli.wait_for_service(timeout_sec=5.0):
            return False
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 10.0:
            time.sleep(0.05)
        return bool(fut.done() and fut.result() and fut.result().ok)

    @staticmethod
    def teleport(robot, pose):
        """Move the robot's model in Gazebo. True if Gazebo accepted it."""
        x, y, yaw = pose
        req = (f'name: "{robot}", position: {{x: {x:.3f}, y: {y:.3f}, z: 0.02}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.5f}, '
               f'w: {math.cos(yaw / 2):.5f}}}')
        try:
            out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
                                  '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                                  '--timeout', '3000', '--req', req],
                                 capture_output=True, text=True, timeout=15)
        except (OSError, subprocess.TimeoutExpired):
            return False
        return 'data: true' in out.stdout

    def battery(self, robot, soc):
        self.inject_pub.publish(String(data=json.dumps(
            {'robot': robot, 'type': 'battery', 'soc': soc})))
        return True
