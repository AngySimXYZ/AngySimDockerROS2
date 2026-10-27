# Copyright 2025 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Integration launch: start `rosbridge_server`, both angy_docking nodes,
# and RViz2 in a single `ros2 launch` invocation:
#   - noisy_pose_node               (docking.launch.py)
#   - candidate_trajectory_node     (trajectory_generator.launch.py)
#   - rviz2                         (rviz/config.rviz)
#
# Typical usage:
#
#     ros2 launch angy_docking rosbridge_docking.launch.py
#
# Enable RViz or override the WebSocket port when needed:
#
#     ros2 launch angy_docking rosbridge_docking.launch.py rviz:=true
#     ros2 launch angy_docking rosbridge_docking.launch.py port:=9090

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='9090',
        description='WebSocket port for rosbridge_server (default 9090).',
    )
    address_arg = DeclareLaunchArgument(
        'address',
        default_value='',
        description=(
            'Bind address for the WebSocket. Empty string (default) '
            'binds to all interfaces.'
        ),
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Launch RViz2 with the docking config (set true to enable).',
    )

    rosbridge_launch_path = PathJoinSubstitution([
        FindPackageShare('rosbridge_server'),
        'launch',
        'rosbridge_websocket_launch.xml',
    ])
    rosbridge_include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(rosbridge_launch_path),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'address': LaunchConfiguration('address'),
        }.items(),
    )

    docking_launch_path = PathJoinSubstitution([
        FindPackageShare('angy_docking'),
        'launch',
        'docking.launch.py',
    ])
    docking_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(docking_launch_path),
    )

    trajectory_launch_path = PathJoinSubstitution([
        FindPackageShare('angy_docking'),
        'launch',
        'trajectory_generator.launch.py',
    ])
    trajectory_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(trajectory_launch_path),
    )

    rviz_config = PathJoinSubstitution([
        FindPackageShare('angy_docking'),
        'rviz',
        'config.rviz',
    ])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        port_arg,
        address_arg,
        rviz_arg,
        rosbridge_include,
        docking_include,
        trajectory_include,
        rviz_node,
    ])
