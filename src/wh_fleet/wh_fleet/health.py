"""Failure monitor for one robot (no ROS), v8.

The fleet adapter calls `RobotHealth.step` about once a second with what it
knows about the robot: its pose (AMCL), whether RMF has given it a navigate
command that is still open, how well its lidar scan fits the map, and its
battery. The monitor answers with actions for the adapter and reports for
the dispatcher.

Three failures, three detectors:

    stuck    an open navigate command, but the robot moved less than MOVE_M
             in STUCK_S. First the adapter tries to drive it clear
             (`escape_plan`); if it still does not move within GIVE_UP_S it is
             reported failed and its order goes to another robot.
    lost     the scan has fitted the map badly (< LOW_SCORE) for LOST_S. The
             v6 local search has had its chance by then, so the robot is
             stopped, reported failed and the whole map is searched. It is
             released only after a whole-map search gives one clear answer
             (`confirm`): a local re-seed can land on a look-alike place.
    battery  below CRITICAL_SOC (or flat): reported failed, so its order goes
             to another robot while it can still reach its charger.

v10 option (check_first): a bad fit for LOST_S first asks the adapter for a
whole-map search ('lost_check'). Only if some pose clearly away from the
estimate fits clearly better is the robot reported lost; otherwise the scan
was blocked (people, other robots), the timer restarts and the check rests
for QUIET_S. Being blocked lowers the fit everywhere, being lost does not.

A failed robot is reported recovered when it moves again (stuck), when the
scan has fitted well for GOOD_S after a clear whole-map match (lost), or
once charged to OK_SOC (battery).
"""
import math
from collections import deque

import numpy as np

STUCK_S = 30.0
MOVE_M = 0.2
GIVE_UP_S = 20.0
PROBE_S = 30.0       # while failed as stuck, try the escape again this often
LOW_SCORE = 0.5
LOST_S = 10.0
GOOD_SCORE = 0.75
GOOD_S = 5.0
RESEARCH_S = 15.0    # while lost, search the whole map again this often
QUIET_S = 20.0       # v10: after a check found the robot not lost, wait this long
CRITICAL_SOC = 0.10
OK_SOC = 0.30


class RobotHealth:
    def __init__(self, name, check_first=False):
        self.name = name
        self.check_first = check_first   # v10: whole-map check before 'lost'
        self.checking = False            # a lost_check is out
        self.quiet_until = -1e9
        self.dismissed = 0               # bad fits a check put down to a blocked scan
        self.state = 'ok'           # ok | freeing | stuck | lost | battery | flat
        self.since = None           # when the current state began
        self.anchor = None          # (x, y) when it began: has the robot moved since?
        self.track = deque()        # (t, x, y) while a command is open
        self.low_since = None       # scan fit below LOW_SCORE since
        self.good_since = None      # scan fit at or above GOOD_SCORE since
        self.last_action = -1e9
        self.confirmed = False      # lost: a whole-map search gave one clear answer

    def check_result(self, t, x, y, lost):
        """v10: the adapter's answer to 'lost_check'. Returns actions."""
        self.checking = False
        if self.state != 'ok':
            return []
        if lost:
            self.last_action = t
            return self._fail(t, 'lost', x, y) + [('global_search', None)]
        self.dismissed += 1
        self.low_since = None
        self.quiet_until = t + QUIET_S
        return []

    def confirm(self):
        """The adapter's whole-map search found one clear pose (and seeded it)."""
        if self.state == 'lost':
            self.confirmed = True
            self.good_since = None      # the fit must hold for GOOD_S from now

    @property
    def failed(self):
        return self.state in ('stuck', 'lost', 'battery', 'flat')

    def step(self, t, pose, commanded, score, soc, flat):
        """One check. Returns a list of (kind, detail):
            ('escape', None)         drive straight to get clear of whatever holds it
            ('global_search', None)  stop, and search the whole map for the robot
            ('freed', None)          a stuck robot got moving again before giving up
            ('failed', reason)       dispatcher: give this robot's order to another
            ('recovered', reason)    dispatcher: the robot can take orders again
        """
        x, y = pose[0], pose[1]
        self._track(t, x, y, commanded)
        self._score(t, score)
        st = self.state

        if st in ('ok', 'freeing', 'stuck', 'lost'):     # battery outranks the rest
            if flat:
                return self._fail(t, 'flat', x, y, report=not self.failed)
            if soc is not None and soc < CRITICAL_SOC:
                return self._fail(t, 'battery', x, y, report=not self.failed)

        if st == 'ok':
            if self.low_since is not None and t - self.low_since >= LOST_S:
                if not self.check_first:
                    self.last_action = t
                    return self._fail(t, 'lost', x, y) + [('global_search', None)]
                if not self.checking and t >= self.quiet_until:
                    self.checking = True
                    return [('lost_check', None)]
            if commanded and self._stalled(t):
                self._enter('freeing', t, x, y)
                self.last_action = t
                return [('escape', None)]
            return []

        if st == 'freeing':
            if self._moved(x, y):
                self._enter('ok', t, x, y)
                return [('freed', None)]
            if t - self.since >= GIVE_UP_S:
                self.last_action = t
                return self._fail(t, 'stuck', x, y, keep_anchor=True)
            return []

        if st == 'stuck':
            if self._moved(x, y):
                self._enter('ok', t, x, y)
                return [('recovered', 'stuck')]
            if t - self.last_action >= PROBE_S:
                self.last_action = t
                return [('escape', None)]
            return []

        if st == 'lost':
            if (self.confirmed and self.good_since is not None
                    and t - self.good_since >= GOOD_S):
                self._enter('ok', t, x, y)
                return [('recovered', 'lost')]
            if t - self.last_action >= RESEARCH_S:
                self.last_action = t
                return [('global_search', None)]
            return []

        if st == 'battery':
            if flat:
                self.state = 'flat'
                return []
            if soc is not None and soc >= OK_SOC:
                self._enter('ok', t, x, y)
                return [('recovered', 'battery')]
            return []

        if st == 'flat':
            if not flat and soc is not None and soc >= OK_SOC:
                self._enter('ok', t, x, y)
                return [('recovered', 'flat')]
        return []

    # --- helpers -----------------------------------------------------------------
    def _enter(self, state, t, x, y):
        self.state, self.since, self.anchor = state, t, (x, y)
        self.track.clear()
        self.confirmed = False
        if state == 'ok':
            self.low_since = self.good_since = None

    def _fail(self, t, reason, x, y, report=True, keep_anchor=False):
        anchor = self.anchor
        self._enter(reason, t, x, y)
        if keep_anchor and anchor is not None:
            self.anchor = anchor
        return [('failed', reason)] if report else []

    def _track(self, t, x, y, commanded):
        if not commanded:
            self.track.clear()
            return
        self.track.append((t, x, y))
        while len(self.track) > 1 and self.track[1][0] <= t - STUCK_S:
            self.track.popleft()

    def _score(self, t, score):
        if score is None:
            return
        if score < LOW_SCORE:
            self.low_since = t if self.low_since is None else self.low_since
        else:
            self.low_since = None
        if score >= GOOD_SCORE:
            self.good_since = t if self.good_since is None else self.good_since
        else:
            self.good_since = None

    def _stalled(self, t):
        """Open command for STUCK_S, and every pose in that time within MOVE_M."""
        if not self.track or self.track[0][0] > t - STUCK_S:
            return False
        xs = [p[1] for p in self.track]
        ys = [p[2] for p in self.track]
        return math.hypot(max(xs) - min(xs), max(ys) - min(ys)) < MOVE_M

    def _moved(self, x, y):
        return self.anchor is not None and math.dist(self.anchor, (x, y)) >= MOVE_M


def escape_plan(ranges, angle_min, angle_inc, lidar_x, half_len=0.32, half_wid=0.28,
                margin=0.08, want=0.35, prefer=0):
    """Drive straight forwards or backwards, whichever has more room, to get
    clear of a wall the robot has been pushed against. Nav2's own back-up
    refuses there: its costmap already counts the robot as touching.

    `prefer` (+1 or -1) keeps that direction while it has room for the whole
    move: a lost robot nudged to get a new view must keep going one way, or
    in an aisle it only rocks back and forth and keeps the same view.

    Room is measured with the raw lidar, in the lane the footprint sweeps.
    Returns (direction, distance): +1 forwards, -1 backwards, or (0, 0.0)
    if neither way has room.
    """
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05)
    x = lidar_x + r[ok] * np.cos(a[ok])        # beam end points, robot frame
    y = r[ok] * np.sin(a[ok])
    lane = np.abs(y) <= half_wid + 0.03
    ahead = x[lane & (x > half_len)] - half_len
    behind = -x[lane & (x < -half_len)] - half_len
    room_f = float(ahead.min()) if len(ahead) else 10.0
    room_b = float(behind.min()) if len(behind) else 10.0
    if prefer and (room_f if prefer > 0 else room_b) - margin >= want:
        direction, room = prefer, (room_f if prefer > 0 else room_b)
    else:
        direction, room = (1, room_f) if room_f >= room_b else (-1, room_b)
    dist = min(want, room - margin)
    return (direction, dist) if dist >= 0.05 else (0, 0.0)
