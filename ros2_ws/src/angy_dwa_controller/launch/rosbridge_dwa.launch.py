# Copyright 2025 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Integration launch: start `rosbridge_server` plus the
# `angy_dwa_controller` C++ DWA node in a single `ros2 launch`
# invocation. Equivalent to running
#
#     ros2 launch rosbridge_server rosbridge_websocket_launch.xml
#     ros2 launch angy_dwa_controller dwa.launch.py
#
# side by side, except the bridge stays attached to this launch's
# lifecycle.
#
# The controller-only launch (`dwa.launch.py`) remains the minimal
# entry point — this file includes it verbatim via FindPackageShare so
# the two stay in sync.
#
# A goal declared in the simulator scenario is published by the app on
# `/goal_pose`; this launch file does not parse browser-selected scenario
# JSON. The controller's `goal_x` / `goal_y` arguments remain standalone
# fallbacks until that live goal arrives.
#
# Typical usage:
#
#     ros2 launch angy_dwa_controller rosbridge_dwa.launch.py \
#         goal_x:=2.0 goal_y:=2.0
#
# `rosbridge_server` listens on `ws://localhost:<port>` (default 9090)
# and `rosapi` is started automatically by the upstream XML.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    # ----- rosbridge_server arguments --------------------------------------
    #
    # Matches the surface area used by `angy_sim_topics/launch/web_test.launch.py`
    # so deployments that swap between the two see identical args.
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
            'binds to all interfaces, which is what you want when '
            'running inside Docker with --network host so the host '
            'browser can reach ws://localhost:<port>.'
        ),
    )

    # ----- Include rosbridge_websocket_launch.xml --------------------------
    #
    # Resolved via FindPackageShare so this works against any
    # `ros-${ROS_DISTRO}-rosbridge-server` install — no hard-coded paths.
    # `AnyLaunchDescriptionSource` accepts XML/YAML/Python launch files
    # transparently, so the include keeps working if rosbridge ever
    # switches its bundled launch format.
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

    # ----- Include the controller-only DWA launch --------------------------
    #
    # `dwa.launch.py` already declares every DWA parameter as a launch
    # argument with the canonical default. Including it from here means
    # `--show-args` surfaces all of them automatically and a single
    # invocation of this launch file accepts the same arg names as the
    # controller-only launch (e.g. `goal_x:=2.0`). We never duplicate
    # the DWA arg list locally — the controller launch stays the source
    # of truth.
    dwa_launch_path = PathJoinSubstitution([
        FindPackageShare('angy_dwa_controller'),
        'launch',
        'dwa.launch.py',
    ])
    dwa_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(dwa_launch_path),
    )

    return LaunchDescription([
        port_arg,
        address_arg,
        rosbridge_include,
        dwa_include,
    ])
