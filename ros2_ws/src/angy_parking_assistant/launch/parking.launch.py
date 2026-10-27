# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Launch the angy_parking_assistant node with `use_sim_time:=true`.
#
# The node reads the bay from the goal the simulator publishes on
# `/goal_pose` when robot-waver-docking.json loads: the goal is the parked
# pose, heading out of the bay. Everything else has a default tuned for the
# Waver in that scenario and can be overridden here, e.g.
#
#     ros2 launch angy_parking_assistant parking.launch.py park_speed:=0.1

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _arg(name: str, default: str, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def generate_launch_description() -> LaunchDescription:
    args = [
        _arg('use_sim_time', 'true', 'Honor /clock published by the simulator.'),
        _arg('scan_topic', '/scan', 'LaserScan topic to subscribe to.'),
        _arg('pose_topic', '/sim/waver/noisy_pose',
             'PoseWithCovarianceStamped topic to subscribe to.'),
        _arg('goal_topic', '/goal_pose',
             'PoseStamped topic with the parked pose, heading out of the bay.'),
        _arg('cmd_vel_topic', '/cmd_vel', 'Twist topic to publish to.'),
        _arg('use_fallback_goal', 'true',
             'Start from goal_x/goal_y/goal_yaw until a live /goal_pose arrives.'),
        _arg('goal_x', '2.22', 'Fallback parked pose x (m).'),
        _arg('goal_y', '0.0', 'Fallback parked pose y (m).'),
        _arg('goal_yaw', '3.14159265358979', 'Fallback parked heading, out of the bay (rad).'),
        _arg('bay_width', '0.9', 'Bay width between its side walls (m).'),
        _arg('bay_depth', '0.45', 'Bay depth from mouth to back wall (m).'),
        _arg('waypoint_distance', '0.5',
             'Waypoint distance outside the mouth, on the bay axis (m).'),
        _arg('c1', '4.5', 'Curvature limit of the virtual car (1/m).'),
        _arg('c2', '8.0', 'Curvature rate limit (1/(m s)).'),
        _arg('park_speed', '0.15', 'Speed backing in (m/s).'),
        _arg('correct_speed', '0.12', 'Speed of a forward correction (m/s).'),
        _arg('control_rate_hz', '20.0', 'Control period rate (Hz).'),
        _arg('display_rate_hz', '2.0', 'Field, bay and preview publish rate (Hz).'),
    ]

    node = Node(
        package='angy_parking_assistant',
        executable='parking_node',
        name='angy_parking_assistant',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'pose_topic': LaunchConfiguration('pose_topic'),
            'goal_topic': LaunchConfiguration('goal_topic'),
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'use_fallback_goal': LaunchConfiguration('use_fallback_goal'),
            'goal_x': LaunchConfiguration('goal_x'),
            'goal_y': LaunchConfiguration('goal_y'),
            'goal_yaw': LaunchConfiguration('goal_yaw'),
            'bay_width': LaunchConfiguration('bay_width'),
            'bay_depth': LaunchConfiguration('bay_depth'),
            'waypoint_distance': LaunchConfiguration('waypoint_distance'),
            'c1': LaunchConfiguration('c1'),
            'c2': LaunchConfiguration('c2'),
            'park_speed': LaunchConfiguration('park_speed'),
            'correct_speed': LaunchConfiguration('correct_speed'),
            'control_rate_hz': LaunchConfiguration('control_rate_hz'),
            'display_rate_hz': LaunchConfiguration('display_rate_hz'),
        }],
    )

    return LaunchDescription([*args, node])
