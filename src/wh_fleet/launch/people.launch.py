"""People walking in the rack area (v10): spawn, bridge and drive them.

    ros2 launch wh_fleet people.launch.py count:=5 seed:=1 robots:=6 out:=/tmp/x

Start it after the robots are up (scripts/run_v5.sh does, with PEOPLE=<n>).
count:=0 starts nothing.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from wh_fleet.graph import VERTICES
from wh_fleet.people_walk import person_sdf, start_vertices


def people(context):
    count = int(LaunchConfiguration('count').perform(context))
    if count == 0:
        return []
    seed = int(LaunchConfiguration('seed').perform(context))
    actions, bridge = [], []
    for i, v in enumerate(start_vertices(count, seed), 1):
        name = f'person_{i}'
        x, y = VERTICES[v][:2]
        # Spawning stalls the simulation briefly; spread them out.
        actions.append(TimerAction(period=1.0 * (i - 1), actions=[Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', name, '-string', person_sdf(name),
                       '-x', str(x), '-y', str(y), '-z', '0.0'])]))
        bridge += [f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                   f'/model/{name}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                        name='people_bridge', arguments=bridge, output='screen'))
    actions.append(TimerAction(period=1.0 * count + 2.0, actions=[Node(
        package='wh_fleet', executable='people', output='screen',
        parameters=[{'use_sim_time': True, 'count': count, 'seed': seed,
                     'robots': int(LaunchConfiguration('robots').perform(context)),
                     'out': LaunchConfiguration('out').perform(context)}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('count', default_value='5'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('robots', default_value='6'),
        DeclareLaunchArgument('out', default_value='people'),
        OpaqueFunction(function=people),
    ])
