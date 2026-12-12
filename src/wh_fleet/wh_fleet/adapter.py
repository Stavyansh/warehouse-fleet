"""Open-RMF fleet adapter for the warehouse AMRs (EasyFullControl, Python).

RMF decides *where* each robot goes next (waypoint by waypoint along the nav
graph) and *when* (it books floor space in the traffic schedule and holds a
robot back if another has booked the lane). This adapter is the bridge:

    RMF  --navigate(destination)-->  adapter  --NavigateToPose-->  robot<k> Nav2
    RMF  <--update(position)-------  adapter  <--TF map->base_footprint--  robot<k>

Each robot runs in its own namespace with its own TF tree (see v4), so the
adapter keeps one TF buffer per robot, filled from robot<k>/tf.

Since v6 the adapter also checks each robot's localisation once a second by
matching its lidar scan to the map (relocalise.py). A robot whose AMCL
estimate has gone wrong gets its goal cancelled, AMCL re-seeded at the pose
that fits the scan, and its current RMF command sent again.

Since v7 each robot also has a simulated battery (battery.py), driven by
its wheel odometry speed, charged while it stands on its own charger, and
reported to RMF as the state of charge. A flat robot stops and refuses
commands.

Since v8 (parameter monitor:=true) a failure monitor (health.py) watches
each robot for being stuck, lost or low on battery. It drives a stuck robot
clear of a wall, stops a lost robot and searches the whole map for it, and
reports failures and recoveries on /wh_fleet/health so the dispatcher can
give the robot's order to another robot. /wh_fleet/inject is a test hook
that sets a robot's simulated battery (a battery fault).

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
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

import rmf_adapter
import rmf_adapter.easy_full_control as rmf_easy
from rmf_adapter import Adapter

from .battery import CHARGER_RADIUS_M, Battery, BatteryParams
from .graph import VERTICES
from .health import RobotHealth, escape_plan
from .relocalise import MapMatcher, lost_check, verdict

LEVEL = 'L1'
RETRIES = 3          # Nav2 attempts per RMF navigate command before giving up
LOW_SCORE = 0.5      # scan-to-map fit below this for LOW_FOR_S starts a search
LOW_FOR_S = 3.0
SEARCH_M = (3.0, 6.0)   # search radius; the wider one only when Nav2 keeps failing
COOLDOWN_S = 10.0    # no new re-localisation this soon after the last one
BATTERY_LOG_S = 10.0
ESCAPE_MPS = 0.1     # v8: speed of the straight escape from a wall
UNIQUE_SCORE = 0.75  # v8: a whole-map match is trusted only if it fits this well ...
UNIQUE_MARGIN = 0.05 # ... and beats the best match elsewhere by this much
NUDGE_M = 0.5        # v8: after an unclear whole-map match, move this far for a new view


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Robot:
    """One AMR: its TF buffer, its Nav2 action client and the current RMF command."""

    def __init__(self, node, name, config, fleet_handle, log, matcher=None,
                 battery=None, charger=None, monitor=False, report=None, seen_score=False,
                 check_first=False):
        self.node, self.name, self.config, self.fleet = node, name, config, fleet_handle
        self.log, self.matcher = log, matcher
        self.battery = battery          # Battery, or None = not modelled (always full)
        self.charger = charger          # (x, y) of this robot's charger
        self.speed = 0.0                # from wheel odometry
        self.last_step = None
        self.last_battery_log = -1e9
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
        self.dest = None            # (x, y, yaw) of the current RMF command
        self.scan = None            # latest lidar scan
        self.lidar_x = None         # lidar offset ahead of base_footprint (m), from TF
        self.low_since = None       # when the scan fit first dropped below LOW_SCORE
        self.last_reloc = -1e9
        self.check_lock = threading.Lock()
        self.last_score = None          # latest scan-to-map fit (periodic check)
        self.health = RobotHealth(name, check_first) if monitor else None
        self.health_lock = threading.Lock()     # step() and check_result() run on two threads
        # v10: the monitor judges 'lost' on score_seen (ignores beams that hit
        # unmapped things such as people) instead of the plain scan fit.
        self.seen_score = seen_score
        self.report = report            # v8: publishes health reports for the dispatcher
        self.hold = False               # v8: lost, so no Nav2 goals until found again
        self.unclear = False            # v8: the last whole-map search was not clear
        self.nudge_dir = 0              # v8: direction of the last nudge (kept while lost)
        self.cmd_vel = node.create_publisher(TwistStamped, f'/{name}/cmd_vel', 10)
        node.create_subscription(LaserScan, f'/{name}/scan', self.on_scan,
                                 qos_profile_sensor_data, callback_group=group)
        self.initialpose = node.create_publisher(PoseWithCovarianceStamped,
                                                 f'/{name}/initialpose', 10)
        if battery is not None:
            node.create_subscription(Odometry, f'/{name}/odom', self.on_odom, 20,
                                     callback_group=group)

    # --- state -----------------------------------------------------------------
    def on_tf(self, msg):
        for t in msg.transforms:
            self.tf.set_transform(t, 'tf')

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf.set_transform_static(t, 'tf_static')

    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def step_battery(self, pose):
        """Advance the simulated battery; returns the SoC to report."""
        if self.battery is None:
            return 1.0
        now = self.node.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_step is None else max(0.0, now - self.last_step)
        self.last_step = now
        was_flat = self.battery.flat
        at_charger = math.dist(pose[:2], self.charger) < CHARGER_RADIUS_M
        charging = self.battery.step(dt, self.speed, at_charger)
        if now - self.last_battery_log >= BATTERY_LOG_S:
            self.last_battery_log = now
            self.log('battery', self.name, soc=round(self.battery.soc, 4), charging=charging)
        if self.battery.flat and not was_flat:
            self.log('flat', self.name, pose=[round(v, 3) for v in pose])
            self.halt()
        return self.battery.soc

    def halt(self):
        """Flat battery: stop driving. The RMF command stays open."""
        with self.lock:
            self.cmd += 1
            goal, self.goal = self.goal, None
        if goal is not None:
            goal.cancel_goal_async()

    def pose(self, at=None):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', at or Time())
        except Exception:
            return None
        p, q = t.transform.translation, t.transform.rotation
        return [p.x, p.y, yaw_of(q)]

    def update(self):
        pose = self.pose()
        if pose is None:
            return
        state = rmf_easy.RobotState(LEVEL, pose, self.step_battery(pose))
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
            self.dest = (x, y, dest.yaw)
        self.log('navigate', self.name, cmd=cmd, x=x, y=y, yaw=dest.yaw,
                 waypoint=dest.graph_index)
        self.send(cmd, x, y, dest.yaw, attempt=1)

    def send(self, cmd, x, y, yaw, attempt):
        if self.battery is not None and self.battery.flat:
            self.log('refused_flat', self.name, cmd=cmd)
            return
        if self.hold:
            self.log('held_lost', self.name, cmd=cmd)
            return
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
        else:   # Nav2 keeps refusing: is the robot lost?
            threading.Thread(target=self.check_localisation, args=('nav2',),
                             daemon=True).start()
        # After the last attempt the command stays open: RMF sees the robot
        # not progressing and its delay grows, which the benchmark counts.

    # --- localisation check ----------------------------------------------------
    def beams(self):
        scan = self.scan
        if scan is None or self.matcher is None:
            return None, None
        if self.lidar_x is None:
            try:
                t = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time())
                self.lidar_x = t.transform.translation.x
            except Exception:
                return None, None
        try:
            pose = self.pose(Time.from_msg(scan.header.stamp))
        except Exception:
            pose = None
        pose = pose or self.pose()
        if pose is None:
            return None, None
        return pose, MapMatcher.beams(scan.ranges, scan.angle_min, scan.angle_increment,
                                      self.lidar_x, scan.range_max)

    def check_localisation(self, reason='periodic'):
        """Called once a second (reason 'periodic') and when Nav2 keeps failing
        ('nav2'). Re-localises the robot if another pose fits the scan clearly
        better than AMCL's estimate."""
        if not self.check_lock.acquire(blocking=False):
            return
        try:
            now = self.node.get_clock().now().nanoseconds * 1e-9
            pose, beams = self.beams()
            if pose is None:
                return
            score = self.matcher.score(pose, beams)
            if reason == 'periodic':
                extra = {}
                if self.seen_score:
                    seen = self.matcher.score_seen(pose, beams)
                    self.last_score = seen          # None: too few beams to judge
                    extra['seen'] = None if seen is None else round(seen, 3)
                else:
                    self.last_score = score
                self.log('loc', self.name, pose=[round(v, 3) for v in pose],
                         score=round(score, 3), **extra)
                if score >= LOW_SCORE:
                    self.low_since = None
                    return
                self.low_since = self.low_since or now
                if now - self.low_since < LOW_FOR_S:
                    return
            if now - self.last_reloc < COOLDOWN_S:
                return
            radii = SEARCH_M if reason == 'nav2' else SEARCH_M[:1]
            lost, best, s_now, s_best, radius = verdict(self.matcher, pose, beams, radii)
            self.log('loc_search', self.name, reason=reason, radius=radius, lost=lost,
                     pose=[round(v, 3) for v in pose], best=[round(v, 3) for v in best],
                     score=round(s_now, 3), best_score=round(s_best, 3))
            if lost:
                self.relocalise(best, now)
        finally:
            self.check_lock.release()

    def relocalise(self, best, now):
        with self.lock:
            self.cmd += 1                       # results of the old goal are ignored
            goal, self.goal = self.goal, None
            resume = self.execution is not None and self.dest is not None
        if goal is not None:
            goal.cancel_goal_async()
        self.seed(best)
        self.last_reloc, self.low_since = now, None
        self.log('relocalised', self.name, to=[round(v, 3) for v in best], resume=resume)
        time.sleep(2.0)                          # let AMCL settle on the new pose
        if resume:
            self.resume()

    def seed(self, best):
        """Re-seed AMCL at `best` (x, y, yaw)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = best[0], best[1]
        msg.pose.pose.orientation.z = math.sin(best[2] / 2)
        msg.pose.pose.orientation.w = math.cos(best[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2 * 4       # (0.1 m)^2
        cov[35] = math.radians(5) ** 2
        msg.pose.covariance = cov
        self.initialpose.publish(msg)

    def resume(self):
        """Send the open RMF command to Nav2 again (after a re-seed or an escape)."""
        with self.lock:
            if self.execution is None or self.dest is None:
                return
            self.cmd += 1
            cmd = self.cmd
            x, y, yaw = self.dest
        self.log('resend', self.name, cmd=cmd, x=x, y=y)
        self.send(cmd, x, y, yaw, attempt=1)

    def drop_goal(self):
        """Cancel the Nav2 goal; its result is ignored. The RMF command stays open."""
        with self.lock:
            self.cmd += 1
            goal, self.goal = self.goal, None
        if goal is not None:
            goal.cancel_goal_async()

    # --- failure monitor (v8) --------------------------------------------------
    def health_step(self):
        if self.health is None:
            return
        pose = self.pose()
        if pose is None:
            return
        now = self.node.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            commanded = self.execution is not None
        soc = self.battery.soc if self.battery is not None else None
        flat = self.battery.flat if self.battery is not None else False
        with self.health_lock:
            actions = self.health.step(now, pose, commanded, self.last_score, soc, flat)
        self.handle_health(now, pose, actions)

    def handle_health(self, now, pose, actions):
        for kind, detail in actions:
            if kind in ('failed', 'recovered', 'freed'):
                self.log(f'health_{kind}', self.name, reason=detail,
                         pose=[round(v, 3) for v in pose])
                if self.report is not None and kind != 'freed':
                    self.report({'t': now, 'robot': self.name, 'event': kind,
                                 'reason': detail})
            if kind == 'failed' and detail == 'lost':
                self.hold = True
                self.drop_goal()
            elif kind == 'recovered':
                self.hold, self.nudge_dir = False, 0
                threading.Thread(target=self.resume, daemon=True).start()
            elif kind == 'escape':
                threading.Thread(target=self.escape, daemon=True).start()
            elif kind == 'global_search':
                threading.Thread(target=self.global_search, daemon=True).start()
            elif kind == 'lost_check':
                threading.Thread(target=self.lost_check, daemon=True).start()

    def escape(self, want=0.35, resume=True, tag='escape', prefer=0):
        """Drive straight forwards or backwards, slowly, to get clear of a wall
        (or, while lost, to see the place from a slightly different spot).
        Returns the direction driven (0 = no room)."""
        scan = self.scan
        if scan is None:
            return 0
        d, dist = escape_plan(scan.ranges, scan.angle_min, scan.angle_increment,
                              self.lidar_x or 0.0, want=want, prefer=prefer)
        self.log(tag, self.name, direction=d, dist=round(dist, 2))
        if d == 0:
            return 0
        self.drop_goal()
        time.sleep(0.5)
        clock = self.node.get_clock()
        t0 = clock.now().nanoseconds * 1e-9
        msg = TwistStamped()
        msg.header.frame_id = 'base_footprint'
        while clock.now().nanoseconds * 1e-9 - t0 < dist / ESCAPE_MPS:
            msg.header.stamp = clock.now().to_msg()
            msg.twist.linear.x = d * ESCAPE_MPS
            self.cmd_vel.publish(msg)
            time.sleep(0.05)
        msg.header.stamp = clock.now().to_msg()
        msg.twist.linear.x = 0.0
        self.cmd_vel.publish(msg)
        time.sleep(1.0)
        if resume and not self.hold:
            self.resume()
        return d

    def lost_check(self):
        """v10: the scan has fitted badly for a while. Lost, or just blocked?
        Search the whole map (the robot keeps driving): lost only if a pose
        clearly away from the estimate fits clearly better (relocalise.lost_check)."""
        lost, pose = False, None
        try:
            with self.check_lock:
                pose, beams = self.beams()
                if pose is not None:
                    lost, best, now_s, s = lost_check(self.matcher, pose, beams)
                    self.log('lost_check', self.name, pose=[round(v, 3) for v in pose],
                             best=[round(v, 3) for v in best] if best else None,
                             score=round(now_s, 3), best_score=round(s, 3), lost=lost)
        finally:
            now = self.node.get_clock().now().nanoseconds * 1e-9
            p = pose or self.pose() or (0.0, 0.0, 0.0)
            with self.health_lock:
                actions = self.health.check_result(now, p[0], p[1], lost)
            self.handle_health(now, p, actions)

    def global_search(self):
        """Lost: stop, then search the whole map for the pose that fits the scan."""
        if not self.check_lock.acquire(blocking=False):
            return
        try:
            self.drop_goal()
            if self.unclear:                     # same view, same answer: move on, one way
                self.nudge_dir = self.escape(want=NUDGE_M, resume=False, tag='nudge',
                                             prefer=self.nudge_dir) or self.nudge_dir
            time.sleep(1.0)                      # let the robot stop
            pose, beams = self.beams()
            if beams is None:
                return
            best, s, runner = self.matcher.global_search(beams)
            unique = best is not None and s >= UNIQUE_SCORE and s - runner >= UNIQUE_MARGIN
            self.log('global_search', self.name, pose=[round(v, 3) for v in pose],
                     best=[round(v, 3) for v in best] if best else None,
                     score=round(s, 3), runner_up=round(runner, 3), unique=unique)
            self.unclear = not unique
            if unique:
                self.seed(best)
                self.last_reloc = self.node.get_clock().now().nanoseconds * 1e-9
                if self.health is not None:
                    self.health.confirm()
        finally:
            self.check_lock.release()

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
        monitor = bool(self.declare_parameter('monitor', False).value)
        seen_score = bool(self.declare_parameter('monitor_seen_score', False).value)
        check_first = bool(self.declare_parameter('monitor_check_first', False).value)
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

        # v7: simulated batteries, if the fleet config accounts for drain
        rmf_fleet = yaml.safe_load(open(config))['rmf_fleet']
        params = (BatteryParams.from_fleet_config(rmf_fleet)
                  if rmf_fleet.get('account_for_battery_drain') else None)
        soc0 = [float(v) for v in
                str(self.declare_parameter('initial_soc', '').value).split(',') if v.strip()]

        map_yaml = self.declare_parameter('map', '').value
        self.matcher = MapMatcher.from_yaml(map_yaml) if map_yaml else None
        names = sorted(fleet_config.known_robots, key=lambda s: int(s[5:]))[:n_robots]
        self.health_pub = self.create_publisher(String, '/wh_fleet/health', 50)
        report = (lambda d: self.health_pub.publish(String(data=json.dumps(d)))) if monitor else None
        self.create_subscription(String, '/wh_fleet/inject', self.on_inject, 10)
        self.robots = []
        for k, n in enumerate(names):
            charger = rmf_fleet['robots'][n]['charger']
            battery = None
            if params is not None:
                battery = Battery(params, soc0[k] if k < len(soc0) else 1.0)
            self.robots.append(Robot(self, n, fleet_config.get_known_robot_configuration(n),
                                     self.fleet, self.log, self.matcher, battery,
                                     VERTICES[charger][:2], monitor, report, seen_score,
                                     check_first))
        self.get_logger().info(f'fleet wh_amr with {names}, failure monitor '
                               f'{"on" if monitor else "off"}')
        threading.Thread(target=self.update_loop, daemon=True).start()
        if self.matcher is not None:
            threading.Thread(target=self.monitor_loop, daemon=True).start()

    def log(self, event, robot, **kw):
        rec = {'t': self.get_clock().now().nanoseconds * 1e-9, 'event': event,
               'robot': robot, **kw}
        self.get_logger().info(json.dumps(rec))
        if self.log_path:
            with self.log_lock, open(self.log_path, 'a') as f:
                f.write(json.dumps(rec) + '\n')

    def on_inject(self, msg):
        """Test hook (v8): {"robot": "robot3", "type": "battery", "soc": 0.05}."""
        d = json.loads(msg.data)
        robot = next((r for r in self.robots if r.name == d.get('robot')), None)
        if robot is None or d.get('type') != 'battery' or robot.battery is None:
            return
        robot.battery.soc = float(d['soc'])
        self.log('inject_battery', robot.name, soc=robot.battery.soc)

    def update_loop(self):
        while rclpy.ok():
            for r in self.robots:
                try:
                    r.update()
                except Exception as e:   # one robot's error must not stop the others
                    self.get_logger().error(f'{r.name} update failed: {e}')
            time.sleep(0.1)


    def monitor_loop(self):
        while rclpy.ok():
            for r in self.robots:
                try:
                    r.check_localisation()
                except Exception as e:
                    self.get_logger().error(f'{r.name} localisation check failed: {e}')
                try:
                    r.health_step()
                except Exception as e:
                    self.get_logger().error(f'{r.name} health check failed: {e}')
            time.sleep(1.0)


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
        rclpy.try_shutdown()
