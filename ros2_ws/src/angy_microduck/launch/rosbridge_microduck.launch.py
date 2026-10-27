# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Integration launch: `rosbridge_server` plus the Microduck policy node in one
# `ros2 launch`, which is what `repo_scripts/launch_microduck.sh` runs.
# Equivalent to
#
#     ros2 launch rosbridge_server rosbridge_websocket_launch.xml
#     ros2 launch angy_microduck microduck.launch.py
#
# side by side, except the bridge stays attached to this launch's lifecycle.
# Load the `robot-microduck-ros` scenario in the simulator, connect to
# ws://localhost:9090, and the keyboard walks the robot.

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
        description=(
            'Bind address for the WebSocket. Empty (default) binds every '
            'interface, so the host browser reaches ws://localhost:<port>.'
        ),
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

    # The node-only launch declares every policy argument, so they are all
    # accepted here too (e.g. `action_scale:=0.9`).
    microduck_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('angy_microduck'),
            'launch',
            'microduck.launch.py',
        ])),
    )

    return LaunchDescription([
        port_arg,
        address_arg,
        rosbridge_include,
        microduck_include,
    ])
