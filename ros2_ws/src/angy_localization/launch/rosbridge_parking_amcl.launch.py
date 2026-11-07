# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# rosbridge_parking.launch.py on AMCL: rosbridge_server, the localization in
# this package, and the parking assistant reading /localization/pose instead
# of the simulator's noisy pose. For robot-waver-docking-amcl.json.
#
#     ros2 launch angy_localization rosbridge_parking_amcl.launch.py
#     ros2 launch angy_localization rosbridge_parking_amcl.launch.py port:=9090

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

    localization_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('angy_localization'),
            'launch',
            'localization.launch.py',
        ])),
    )

    parking_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('angy_parking_assistant'),
            'launch',
            'parking.launch.py',
        ])),
        launch_arguments={'pose_topic': '/localization/pose'}.items(),
    )

    return LaunchDescription([
        port_arg, address_arg, rosbridge_include, localization_include, parking_include,
    ])
