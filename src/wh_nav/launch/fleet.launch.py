"""Warehouse sim + N robots, each with its own namespace, TF tree, AMCL and Nav2.

    ros2 launch wh_nav fleet.launch.py robots:=6               # Gazebo window
    ros2 launch wh_nav fleet.launch.py robots:=3 gui:=false

Robot k is called robot<k> (Gazebo model name and ROS namespace) and starts at
SPAWNS[k-1]. Its Nav2 params are nav2_v4.yaml with AMCL's initial pose set to
that spawn pose.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# (x, y, yaw) in world = map coordinates, spread over the floor so that adding
# robots one at a time adds them in different areas.
SPAWNS = [(4.0, 7.5, 0.0), (26.0, 9.0, 3.1416), (12.0, 2.5, 0.0),
          (4.0, 12.0, 0.0), (26.0, 14.0, 3.1416), (18.0, 2.5, 0.0),
          (11.0, 17.0, 0.0), (19.0, 17.0, 3.1416)]


def robot_name(k):
    return f'robot{k}'


def params_for(src, x, y, yaw):
    """Copy of the Nav2 params with AMCL's initial pose at the spawn pose."""
    d = yaml.safe_load(open(src))
    d['amcl']['ros__parameters']['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix='wh_nav_', delete=False)
    yaml.safe_dump(d, f, sort_keys=False)
    f.close()
    return f.name


def robots(context):
    nav = get_package_share_directory('wh_nav')
    spawn = os.path.join(get_package_share_directory('wh_robot'), 'launch',
                         'spawn_robot.launch.py')
    bringup = os.path.join(get_package_share_directory('nav2_bringup'),
                           'launch', 'bringup_launch.py')
    n = int(LaunchConfiguration('robots').perform(context))
    if not 1 <= n <= len(SPAWNS):
        raise RuntimeError(f'robots must be 1..{len(SPAWNS)}')
    src = os.path.join(nav, 'config', LaunchConfiguration('params').perform(context))
    stagger = float(LaunchConfiguration('stagger').perform(context))
    actions = []
    for k in range(1, n + 1):
        name = robot_name(k)
        x, y, yaw = SPAWNS[k - 1]
        # Spawn robots 2 s apart: spawning stalls the simulation briefly.
        actions.append(TimerAction(period=2.0 * (k - 1), actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn),
            launch_arguments={'namespace': name, 'robot_name': name, 'x': str(x),
                              'y': str(y), 'yaw': str(yaw),
                              'controllers': LaunchConfiguration('controllers')}.items())]))
        nav_ld = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'namespace': name, 'use_namespace': 'True',
                'map': os.path.join(nav, 'maps', 'warehouse.yaml'),
                'params_file': params_for(src, x, y, yaw),
                'use_sim_time': 'True', 'autostart': 'True',
            }.items())
        # Gazebo and the controllers need a head start before Nav2 needs TF;
        # staggering spreads the start-up CPU load.
        actions.append(TimerAction(period=2.0 * n + 6.0 + stagger * (k - 1), actions=[nav_ld]))
    return actions


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('wh_world'), 'launch', 'sim.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='3'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('controllers', default_value='controllers.yaml'),
        DeclareLaunchArgument('params', default_value='nav2_v4.yaml',
                              description='file in wh_nav/config'),
        DeclareLaunchArgument('stagger', default_value='4.0',
                              description='seconds between robots starting Nav2'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'spawn_robot': 'false'}.items()),
        OpaqueFunction(function=robots),
    ])
