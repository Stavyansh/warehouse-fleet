"""Warehouse world in Gazebo Harmonic plus one AMR.

    ros2 launch wh_world sim.launch.py            # with Gazebo window
    ros2 launch wh_world sim.launch.py gui:=false # headless (server only)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = os.path.join(get_package_share_directory('wh_world'), 'worlds', 'warehouse.sdf')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'),
                             'launch', 'gz_sim.launch.py')
    robot_launch = os.path.join(get_package_share_directory('wh_robot'),
                                'launch', 'spawn_robot.launch.py')
    gui = LaunchConfiguration('gui')

    def gz(extra):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': f'-r {extra}{world}',
                              'on_exit_shutdown': 'true'}.items(),
            condition=(IfCondition(gui) if not extra else UnlessCondition(gui)))

    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                 output='screen')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_launch),
        launch_arguments={'namespace': LaunchConfiguration('namespace'),
                          'x': LaunchConfiguration('x'),
                          'y': LaunchConfiguration('y'),
                          'yaw': LaunchConfiguration('yaw'),
                          'controllers': LaunchConfiguration('controllers')}.items(),
        condition=IfCondition(LaunchConfiguration('spawn_robot')))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('x', default_value='4.0'),
        DeclareLaunchArgument('y', default_value='7.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('controllers', default_value='controllers.yaml'),
        DeclareLaunchArgument('spawn_robot', default_value='true'),
        gz(''), gz('-s --headless-rendering '), clock, robot,
    ])
