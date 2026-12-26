# Copyright 2025 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Launch the angy_dwa_controller node with `use_sim_time:=true`.
#
# The controller depends on the simulator's `/clock` for freshness
# checks, so sim time is forced on by default. The simulator publishes a
# scenario-declared goal to `/goal_pose` through rosbridge; `goal_x` and
# `goal_y` are only standalone fallbacks before any live goal is received.
# Override common DWA parameters via launch args, e.g.
#
#     ros2 launch angy_dwa_controller dwa.launch.py goal_x:=2.0 goal_y:=2.0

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
        _arg('pose_topic', '/sim/ego/noisy_pose',
             'PoseWithCovarianceStamped topic to subscribe to.'),
        _arg('cmd_vel_topic', '/cmd_vel', 'Twist topic to publish to.'),
        _arg('reference_path_topic', '/dwa/reference_path',
             'Path topic for visualization of the current rollout.'),
        _arg('dynamic_window_topic', '/dwa/dynamic_window',
             'PoseArray topic for visualization of sampled DWA candidate endpoints.'),
        _arg('goal_topic', '/goal_pose',
             'PoseStamped topic for live goal updates from the UI.'),
        _arg('goal_x', '2.0', 'World-frame goal X (metres, fallback when no live goal).'),
        _arg('goal_y', '2.0', 'World-frame goal Y (metres, fallback when no live goal).'),
        _arg('control_rate_hz', '10.0', 'DWA replan / publish rate (Hz).'),
        _arg('path_publish_rate_hz', '2.0', 'Reference path publish rate (Hz).'),
        _arg('prediction_time', '2.5', 'DWA rollout horizon (s).'),
        _arg('dt', '0.1', 'DWA rollout step (s).'),
        _arg('robot_radius', '0.4', 'Robot footprint radius (m).'),
        _arg('max_linear_velocity', '1.0', 'Max forward speed (m/s).'),
        _arg('min_linear_velocity', '0.0', 'Min forward speed (m/s).'),
        _arg('max_angular_velocity', '1.5', 'Max yaw rate (rad/s).'),
        _arg('max_linear_acceleration', '0.8', 'Max linear acceleration (m/s^2).'),
        _arg('max_angular_acceleration', '2.0', 'Max angular acceleration (rad/s^2).'),
        _arg('linear_samples', '9', 'Linear velocity samples per window.'),
        _arg('angular_samples', '25', 'Angular velocity samples per window.'),
        _arg('goal_weight', '5.0', 'Cost weight on goal distance.'),
        _arg('clearance_weight', '0.4', 'Cost weight on obstacle clearance.'),
        _arg('speed_weight', '0.4', 'Cost weight on forward speed.'),
        _arg('goal_tolerance', '0.25', 'Distance-to-goal stop threshold (m).'),
        _arg('obstacle_timeout_sec', '0.5',
             'Stop if no scan in this sim-time window (s).'),
        _arg('pose_timeout_sec', '0.5',
             'Stop if no pose in this sim-time window (s).'),
        _arg('lidar_x', '0.3',
             'Lidar mount ahead of the robot origin (m); dwa-lidar-controller: 0.3.'),
        _arg('lidar_y', '0.0', 'Lidar mount to the left of the robot origin (m).'),
        _arg('lidar_yaw', '0.0', 'Lidar mount yaw in the robot frame (rad).'),
    ]
    forwarded = [a.name for a in args if a.name != 'use_sim_time']
    params = [{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    for name in forwarded:
        params.append({name: LaunchConfiguration(name)})

    node = Node(
        package='angy_dwa_controller',
        executable='dwa_node',
        name='angy_dwa_controller',
        output='screen',
        parameters=params,
    )
    return LaunchDescription([*args, node])
