#!/usr/bin/env python3
"""Build our Nav2 params from Nav2's installed defaults plus explicit overrides.

    make_params.py <nav2 default params> <out.yaml> v2|v3|v4|v6|v7|v9|v9b|v10a

v2 = baseline: NavFn planner + DWB controller (the classic setup).
v3 = Smac 2D planner + MPPI controller, wider/softer inflation (tuned on dev seeds).
v4 = v3 with per-robot topic names, for namespaced fleet bringup.
v6 = v4 with AMCL beam skipping on (ignore beams that hit unmapped objects,
     such as other robots).
v7 = v6 with a behaviour tree that recovers from "Start occupied".
v9 = v7 with my costmap layer (wh_costmap_layer::RobotPathLayer) in the
     global costmap: cost along the next 3 m of the other robots' plans.
Every change from Nav2's defaults is listed below, so nothing is hidden.
"""
import sys

import yaml

FOOTPRINT = '[[0.32, 0.28], [0.32, -0.28], [-0.32, -0.28], [-0.32, 0.28]]'
V_MAX, W_MAX = 0.8, 1.2

DWB = {
    'plugin': 'dwb_core::DWBLocalPlanner',
    'debug_trajectory_details': False,
    'min_vel_x': 0.0, 'min_vel_y': 0.0, 'max_vel_x': V_MAX, 'max_vel_y': 0.0,
    'max_vel_theta': W_MAX, 'min_speed_xy': 0.0, 'max_speed_xy': V_MAX,
    'min_speed_theta': 0.0,
    'acc_lim_x': 1.0, 'acc_lim_y': 0.0, 'acc_lim_theta': 2.5,
    'decel_lim_x': -1.0, 'decel_lim_y': 0.0, 'decel_lim_theta': -2.5,
    'vx_samples': 20, 'vy_samples': 5, 'vtheta_samples': 20, 'sim_time': 1.7,
    'linear_granularity': 0.05, 'angular_granularity': 0.025,
    'transform_tolerance': 0.2, 'xy_goal_tolerance': 0.25,
    'trans_stopped_velocity': 0.25, 'short_circuit_trajectory_evaluation': True,
    'stateful': True,
    'critics': ['RotateToGoal', 'Oscillation', 'BaseObstacle', 'GoalAlign',
                'PathAlign', 'PathDist', 'GoalDist'],
    'BaseObstacle.scale': 0.02,
    'PathAlign.scale': 32.0, 'PathAlign.forward_point_distance': 0.1,
    'GoalAlign.scale': 24.0, 'GoalAlign.forward_point_distance': 0.1,
    'PathDist.scale': 32.0, 'GoalDist.scale': 24.0,
    'RotateToGoal.scale': 32.0, 'RotateToGoal.slowing_factor': 5.0,
    'RotateToGoal.lookahead_time': -1.0,
}


def p(d, node):
    """ros__parameters dict of a node (costmaps are nested one level)."""
    if node in ('local_costmap', 'global_costmap'):
        return d[node][node]['ros__parameters']
    return d[node]['ros__parameters']


def common(d):
    p(d, 'amcl').update(
        laser_max_range=12.0, set_initial_pose=True,
        initial_pose={'x': 4.0, 'y': 7.5, 'z': 0.0, 'yaw': 0.0})
    p(d, 'bt_navigator').update(robot_base_frame='base_footprint', odom_topic='/odom')
    for c in ('local_costmap', 'global_costmap'):
        cp = p(d, c)
        cp.pop('robot_radius', None)
        cp['robot_base_frame'] = 'base_footprint'
        cp['footprint'] = FOOTPRINT
        cp['inflation_layer'].update(inflation_radius=0.55, cost_scaling_factor=3.0)
        for layer in ('voxel_layer', 'obstacle_layer'):
            if layer in cp:
                cp[layer]['scan'].update(raytrace_max_range=6.0, obstacle_max_range=5.5)
    p(d, 'local_costmap').update(width=4, height=4)
    p(d, 'behavior_server')['robot_base_frame'] = 'base_footprint'
    p(d, 'velocity_smoother').update(max_velocity=[V_MAX, 0.0, W_MAX],
                                     min_velocity=[-0.5, 0.0, -W_MAX],
                                     max_accel=[1.0, 0.0, 2.5], max_decel=[-1.0, 0.0, -2.5])
    p(d, 'docking_server')['base_frame'] = 'base_footprint'
    # Plumbing fix, not tuning: re-stamp smoothed commands when they are sent.
    # With the controller's original stamp, commands delayed by CPU load arrive
    # > 0.5 s old and diff_drive_controller drops them (67-124 per v2 run).
    p(d, 'velocity_smoother')['stamp_smoothed_velocity_with_smoothing_time'] = True
    # Our diff_drive_controller only accepts TwistStamped.
    for n in ('controller_server', 'velocity_smoother', 'collision_monitor',
              'behavior_server', 'docking_server'):
        p(d, n)['enable_stamped_cmd_vel'] = True
    for n in ('loopback_simulator', 'route_server'):
        d.pop(n, None)


def v2(d):
    cs = p(d, 'controller_server')
    cs['FollowPath'] = DWB
    cs['general_goal_checker'].update(xy_goal_tolerance=0.25, yaw_goal_tolerance=0.25)
    p(d, 'planner_server')['GridBased'].update(
        plugin='nav2_navfn_planner::NavfnPlanner', allow_unknown=True)


def v3(d):
    """Smac 2D + MPPI. Values marked TUNED were changed on dev seeds only."""
    cs = p(d, 'controller_server')
    cs['general_goal_checker'].update(xy_goal_tolerance=0.25, yaw_goal_tolerance=0.25)
    m = cs['FollowPath']                       # Nav2's Jazzy MPPI defaults, then:
    m.update(vx_max=V_MAX, vx_min=-0.35, wz_max=W_MAX,
             ax_max=1.0, ax_min=-1.0, az_max=2.5,
             vx_std=0.25, wz_std=0.4,
             prune_distance=2.5,               # >= horizon 56*0.05 s at 0.8 m/s = 2.24 m
             visualize=False)
    m['CostCritic']['consider_footprint'] = True   # rectangular robot, 2 m aisles
    # TUNED: only turn to the goal heading once inside the xy tolerance. At 0.5 m
    # (default) a diff-drive robot that is beside the goal turns to the final
    # heading first and then cannot move sideways: it stalls until a recovery.
    m['GoalAngleCritic']['threshold_to_consider'] = 0.25
    # TUNED: MPPI creeps over the last half metre; the default 0.5 m in 10 s
    # progress rule aborted those final approaches.
    cs['progress_checker']['required_movement_radius'] = 0.2
    pl = p(d, 'planner_server')
    pl['GridBased'] = {
        'plugin': 'nav2_smac_planner::SmacPlanner2D',
        'tolerance': 0.25, 'downsample_costmap': False, 'downsampling_factor': 1,
        'allow_unknown': True, 'max_iterations': 1000000,
        'max_on_approach_iterations': 1000, 'max_planning_time': 2.0,
        'cost_travel_multiplier': 2.0,        # steer to aisle centres
        'use_final_approach_orientation': False,
        'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2,
                     'tolerance': 1.0e-10},
    }
    # Local costmap must cover MPPI's horizon (2.24 m ahead).
    p(d, 'local_costmap').update(width=5, height=5)
    # Wide, gentle inflation: a cost gradient across the whole 2 m aisle, so the
    # planner and MPPI's cost critic keep the robot centred (TUNED).
    for c in ('local_costmap', 'global_costmap'):
        p(d, c)['inflation_layer'].update(inflation_radius=1.0, cost_scaling_factor=4.0)


def v4(d):
    """v3 for a fleet: each robot runs it in its own namespace (robot1, robot2...).

    nav2_bringup (Jazzy) replaces '<robot_namespace>' with '/<namespace>'.
    Absolute topics in Nav2's defaults would be shared by every robot, so they
    are made per-robot here. Nothing else changes from v3.
    """
    v3(d)
    ns = '<robot_namespace>'
    p(d, 'bt_navigator')['odom_topic'] = f'{ns}/odom'
    for c in ('local_costmap', 'global_costmap'):
        cp = p(d, c)
        for layer in ('voxel_layer', 'obstacle_layer'):
            if layer in cp:
                cp[layer]['scan']['topic'] = f'{ns}/scan'
    cm = p(d, 'collision_monitor')
    for name in cm.get('polygons', []):
        if 'footprint_topic' in cm.get(name, {}):
            cm[name]['footprint_topic'] = f'{ns}/local_costmap/published_footprint'


def v6(d):
    """v4 plus AMCL beam skipping.

    In v6 a robot next to another robot at the narrow passage had AMCL flip its
    heading: many beams hit the other robot, which is not on the map. With beam
    skipping, AMCL ignores beams that most particles agree do not fit the map
    (beam_skip_threshold, default 0.3) within beam_skip_distance (0.5 m).
    Only works with the likelihood-field laser model, which we use.
    """
    v4(d)
    p(d, 'amcl')['do_beamskip'] = True


BT_PLACEHOLDER = '<wh_nav_share>'   # replaced by the launch file with wh_nav's share dir


def v7(d):
    """v6 plus a behaviour tree that recovers from "Start occupied".

    Nav2's default tree runs recoveries only for planner errors UNKNOWN,
    NO_VALID_PATH and TIMEOUT. A robot whose centre is inside a wall's inflated
    zone (here: next to the narrow passage, where the saved map has the wall
    ~0.2 m off) gets START_OCCUPIED on every plan and never moves again.
    config/bt/nav_to_pose_v7.xml backs it out 0.3 m first (see the file).
    """
    v6(d)
    p(d, 'bt_navigator')['default_nav_to_pose_bt_xml'] = \
        f'{BT_PLACEHOLDER}/config/bt/nav_to_pose_v7.xml'


ROBOT_PATH_LAYER = {
    'plugin': 'wh_costmap_layer::RobotPathLayer',
    'enabled': True,
    'robot_count': 6,
    'plan_topic': 'plan',
    'lookahead_m': 3.0,
    'radius_m': 0.45,
    'falloff_m': 0.35,
    'peak_cost': 180,
    'tail_cost': 60,
    'max_age_s': 2.0,
}


def v9(d):
    """v7 plus my costmap layer in the global costmap, after inflation (its
    costs are merged with max(), so they are not inflated again). Nav2 replans
    every second, so other robots' plans are at most ~1 s old; older than 2 s
    (a robot that stopped) are dropped."""
    v7(d)
    gc = p(d, 'global_costmap')
    gc['plugins'] = gc['plugins'] + ['robot_path_layer']
    gc['robot_path_layer'] = dict(ROBOT_PATH_LAYER)


def v9b(d):
    """Dev design 2 of v9: a softer layer (peak 100 -> 30 over 2 m), so plans
    bend less off RMF's lanes. Design 1 (v9: 180 -> 60 over 3 m) raised
    failed RMF negotiations on all 3 dev seeds."""
    v9(d)
    p(d, 'global_costmap')['robot_path_layer'].update(lookahead_m=2.0, peak_cost=100, tail_cost=30)


def v10a(d):
    """v10 dev candidate: v7 with a softer local inflation (cost scaling 4.0 ->
    2.5, radius 1.0 m kept), so MPPI's CostCritic sees cost further from an
    obstacle and passes people (and robots) with more room. With 5 people,
    7 of 9 robot-person contacts were the robot's rear corner clipping a
    person it had just passed at the lane side."""
    v7(d)
    p(d, 'local_costmap')['inflation_layer'].update(cost_scaling_factor=2.5)


def main():
    src, out, version = sys.argv[1:4]
    d = yaml.safe_load(open(src))
    common(d)
    {'v2': v2, 'v3': v3, 'v4': v4, 'v6': v6, 'v7': v7, 'v9': v9, 'v9b': v9b, 'v10a': v10a}[version](d)
    with open(out, 'w') as f:
        f.write(f'# Generated by make_params.py ({version}) from Nav2 nav2_params.yaml '
                '(Apache-2.0). Do not edit; change make_params.py.\n')
        yaml.safe_dump(d, f, sort_keys=False)


if __name__ == '__main__':
    main()
