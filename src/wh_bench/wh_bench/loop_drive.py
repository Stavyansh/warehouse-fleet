"""Drive a fixed loop of waypoints using the robot's own pose estimate (no ROS).

The follower is deliberately simple: turn on the spot to face the next
waypoint, then drive towards it with a small heading correction. It only sees
the pose it is given (here: wheel odometry), so any odometry error turns into
a real position error that the ground truth can then reveal.
"""
import math

from .geometry import compose, inverse, wrap

# Loop in world coordinates: a 10 m x 3 m rectangle around the first rack
# block, through the aisles at y = 7.5 and y = 10.5 (see wh_world layout).
WORLD_LOOP = [(14.0, 7.5), (14.0, 10.5), (4.0, 10.5), (4.0, 7.5)]
START = (4.0, 7.5, 0.0)


def loop_in_odom(start=START, loop=WORLD_LOOP, laps=3):
    """Waypoints in the odometry frame (odom starts at the spawn pose)."""
    inv = inverse(start)
    pts = [compose(inv, (x, y, 0.0))[:2] for x, y in loop]
    return pts * laps


class LoopFollower:
    def __init__(self, waypoints, v_max=0.8, w_max=1.2, tol=0.05, turn_tol=0.03):
        self.wps = list(waypoints)
        self.i = 0
        self.v_max, self.w_max = v_max, w_max
        self.tol, self.turn_tol = tol, turn_tol
        self.turning = True

    @property
    def done(self):
        return self.i >= len(self.wps)

    def step(self, pose):
        """Return (v, w) for the current pose (x, y, yaw)."""
        if self.done:
            return 0.0, 0.0
        x, y, th = pose
        gx, gy = self.wps[self.i]
        dist = math.hypot(gx - x, gy - y)
        err = wrap(math.atan2(gy - y, gx - x) - th)
        if dist < self.tol:
            self.i += 1
            self.turning = True
            return 0.0, 0.0
        if self.turning:
            if abs(err) < self.turn_tol:
                self.turning = False
            else:
                return 0.0, max(-self.w_max, min(self.w_max, 2.0 * err))
        v = min(self.v_max, 1.0 * dist)
        if dist > 0.3:
            w = max(-self.w_max, min(self.w_max, 2.0 * err))
        else:
            w = 0.0  # close to the waypoint the bearing is noisy; just roll in
        return v, w
