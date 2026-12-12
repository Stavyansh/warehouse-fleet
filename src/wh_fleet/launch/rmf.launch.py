"""Open-RMF core for the warehouse: traffic schedule, task dispatcher and our
fleet adapter. Start the robots first (wh_nav fleet.launch.py).

    ros2 launch wh_fleet rmf.launch.py robots:=6 [server_uri:=ws://localhost:7878]
        [fleet_config:=fleet_v6.yaml] [map:=<wh_nav share>/maps/warehouse.yaml]
        [initial_soc:=0.9,0.6,...]

server_uri: where RMF sends task and fleet state updates (JSON over websocket);
the v5 benchmark listens there.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('wh_fleet')
    sim = {'use_sim_time': True}
    uri = LaunchConfiguration('server_uri')
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='6'),
        DeclareLaunchArgument('server_uri', default_value=''),
        DeclareLaunchArgument('event_log', default_value=''),
        DeclareLaunchArgument('fleet_config', default_value='fleet.yaml'),
        # v10: nav graph file in wh_fleet/config (variants: see graph.py)
        DeclareLaunchArgument('nav_graph', default_value='nav_graph.yaml'),
        # Map for the adapter's localisation check (v6); empty = check off.
        DeclareLaunchArgument('map', default_value=''),
        # Starting battery per robot, comma-separated (v7; used if the fleet
        # config accounts for battery drain). Empty = all full.
        DeclareLaunchArgument('initial_soc', default_value=''),
        # v8: failure monitor in the adapter (stuck, lost, low battery)
        DeclareLaunchArgument('monitor', default_value='false'),
        # v10: monitor judges 'lost' on the scan fit that ignores unmapped things
        DeclareLaunchArgument('monitor_seen_score', default_value='false'),
        # v10: before 'lost', a whole-map check (lost, or just a blocked scan?)
        DeclareLaunchArgument('monitor_check_first', default_value='false'),
        Node(package='rmf_traffic_ros2', executable='rmf_traffic_schedule',
             name='rmf_traffic_schedule_primary', output='screen', parameters=[sim]),
        Node(package='rmf_task_ros2', executable='rmf_task_dispatcher', output='screen',
             parameters=[sim, {'bidding_time_window': 10.0, 'server_uri': uri,
                               'use_unique_hex_string_with_task_id': True}]),
        Node(package='wh_fleet', executable='fleet_adapter', output='screen',
             parameters=[sim, {'config': PathJoinSubstitution(
                                   [share, 'config', LaunchConfiguration('fleet_config')]),
                               'nav_graph': PathJoinSubstitution(
                                   [share, 'config', LaunchConfiguration('nav_graph')]),
                               'robots': LaunchConfiguration('robots'),
                               'server_uri': uri,
                               'event_log': LaunchConfiguration('event_log'),
                               'map': LaunchConfiguration('map'),
                               'initial_soc': LaunchConfiguration('initial_soc'),
                               'monitor': ParameterValue(LaunchConfiguration('monitor'),
                                                         value_type=bool),
                               'monitor_seen_score': ParameterValue(
                                   LaunchConfiguration('monitor_seen_score'), value_type=bool),
                               'monitor_check_first': ParameterValue(
                                   LaunchConfiguration('monitor_check_first'), value_type=bool)}]),
    ])
