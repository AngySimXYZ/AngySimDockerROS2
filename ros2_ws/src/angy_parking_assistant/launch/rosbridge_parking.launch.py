# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Integration launch: rosbridge_server and the parking assistant in one
# `ros2 launch`, so the simulator's web UI talks to the controller with no
# second terminal.
#
#     ros2 launch angy_parking_assistant rosbridge_parking.launch.py
#     ros2 launch angy_parking_assistant rosbridge_parking.launch.py port:=9090

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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
        description='Bind address for the WebSocket. Empty binds to all interfaces.',
    )

    rosbridge_include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rosbridge_server'),
            'launch',
            'rosbridge_websocket_launch.xml',
        ])),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'address': LaunchConfiguration('address'),
        }.items(),
    )

    parking_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('angy_parking_assistant'),
            'launch',
            'parking.launch.py',
        ])),
    )

    return LaunchDescription([port_arg, address_arg, rosbridge_include, parking_include])
