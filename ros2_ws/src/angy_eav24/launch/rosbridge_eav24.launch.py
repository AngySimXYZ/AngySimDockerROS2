# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# rosbridge_server and the EAV24 driver in one `ros2 launch`, so the
# simulator's page connects and the car is driven with no second terminal.
#
#     ros2 launch angy_eav24 rosbridge_eav24.launch.py \
#         vehicle_params:=/tmp/eav24_vehicle.params.yaml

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
    vehicle_params_arg = DeclareLaunchArgument(
        'vehicle_params',
        description='Parameters file with the car\'s numbers (wheel radius, mass, ...).',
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

    # The required file is handed on by name; the optional arguments of
    # eav24.launch.py (output_dir, ground_friction, ...) reach it from this
    # command line as they are.
    driver_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('angy_eav24'),
            'launch',
            'eav24.launch.py',
        ])),
        launch_arguments={'vehicle_params': LaunchConfiguration('vehicle_params')}.items(),
    )

    return LaunchDescription(
        [port_arg, address_arg, vehicle_params_arg, rosbridge_include, driver_include])
