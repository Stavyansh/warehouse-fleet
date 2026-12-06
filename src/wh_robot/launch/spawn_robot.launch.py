"""Spawn one AMR into a running Gazebo world and start its ROS side.

Starts robot_state_publisher, the Gazebo spawner, the sensor bridge and the
two ros2_control controllers (joint_state_broadcaster, diff_drive_controller).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('wh_robot')
    ns = LaunchConfiguration('namespace')
    name = LaunchConfiguration('robot_name')

    args = [
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('robot_name', default_value='amr'),
        DeclareLaunchArgument('x', default_value='4.0'),
        DeclareLaunchArgument('y', default_value='7.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('controllers', default_value='controllers.yaml',
                              description='file in wh_robot/config'),
    ]

    description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ',
                 os.path.join(share, 'urdf', 'amr.urdf.xacro'),
                 ' namespace:=', ns,
                 ' controllers:=', os.path.join(share, 'config', ''),
                 LaunchConfiguration('controllers')]),
        value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        namespace=ns, output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])

    spawn = Node(
        package='ros_gz_sim', executable='create', namespace=ns, output='screen',
        arguments=['-name', name, '-topic', 'robot_description',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.02', '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', namespace=ns,
        output='screen',
        parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                     'expand_gz_topic_names': True, 'use_sim_time': True}])

    # One spawner for both controllers. Generous switch timeout: while another
    # robot is being spawned, Gazebo can stall this robot's control loop for
    # longer than the 5 s default, and a reply can take longer than the 10 s
    # service-call default (then the spawner retries, finds the controller
    # already active and gives up: seen with 6+ robots in v4).
    spawners = [
        Node(package='controller_manager', executable='spawner', namespace=ns,
             output='screen',
             arguments=['joint_state_broadcaster', 'diff_drive_controller',
                        '--controller-manager', 'controller_manager',
                        '--controller-manager-timeout', '60', '--switch-timeout', '30',
                        '--service-call-timeout', '60'])
    ]

    return LaunchDescription(args + [rsp, spawn, bridge] + spawners)
