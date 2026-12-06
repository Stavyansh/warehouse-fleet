"""Warehouse sim + one robot + Nav2 (AMCL on the prebuilt map).

    ros2 launch wh_nav nav.launch.py                    # Gazebo window
    ros2 launch wh_nav nav.launch.py gui:=false params:=nav2_v2.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    nav = get_package_share_directory('wh_nav')
    sim = os.path.join(get_package_share_directory('wh_world'), 'launch', 'sim.launch.py')
    bringup = os.path.join(get_package_share_directory('nav2_bringup'),
                           'launch', 'bringup_launch.py')

    sim_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'controllers': LaunchConfiguration('controllers')}.items())

    nav_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={
            'map': os.path.join(nav, 'maps', 'warehouse.yaml'),
            'params_file': PathJoinSubstitution([nav, 'config', LaunchConfiguration('params')]),
            'use_sim_time': 'True',
            'autostart': 'True',
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('controllers', default_value='controllers.yaml'),
        DeclareLaunchArgument('params', default_value='nav2_v2.yaml',
                              description='file in wh_nav/config'),
        sim_ld,
        # Give Gazebo and the controllers a head start before Nav2 needs TF.
        TimerAction(period=8.0, actions=[nav_ld]),
    ])
