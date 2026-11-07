# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# The Waver localised on its lidar: encoders and odometry, the map, AMCL,
# and the estimate as a PoseWithCovarianceStamped on /localization/pose.
#
#     ros2 launch angy_localization localization.launch.py
#     ros2 launch angy_localization localization.launch.py initial_x:=0.5 initial_yaw:=1.57
#
# The transforms: map → odom from AMCL, odom → base_footprint from the
# odometry, and base_footprint → lidar_link and → imu_link fixed, from the
# Waver's URDF (lidar_joint on top_shell_link, 33.7 mm up base_joint).

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _arg(name: str, default, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def _static_tf(child: str, x: str, y: str, z: str) -> Node:
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'base_to_{child}',
        arguments=['--x', x, '--y', y, '--z', z,
                   '--frame-id', 'base_footprint', '--child-frame-id', child],
    )


def generate_launch_description() -> LaunchDescription:
    share = FindPackageShare('angy_localization')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    odometry_params = PathJoinSubstitution([share, 'params', 'waver_odometry.yaml'])

    args = [
        _arg('use_sim_time', 'true', 'Honor /clock published by the simulator.'),
        _arg('map', PathJoinSubstitution([share, 'maps', 'robot_waver_docking.yaml']),
             'Map YAML for nav2_map_server.'),
        _arg('amcl_params', PathJoinSubstitution([share, 'params', 'amcl.yaml']),
             'AMCL parameter file.'),
        _arg('initial_x', '-1.25', 'Initial pose x in map (m), the scenario start.'),
        _arg('initial_y', '-1.25', 'Initial pose y in map (m).'),
        _arg('initial_yaw', '0.0', 'Initial heading in map (rad).'),
        _arg('joint_states_topic', '/sim/waver/joint_states',
             "The simulator's wheel joints, the encoders' input."),
        _arg('imu_topic', '/imu/data', "The simulator's IMU, the odometry's heading."),
        _arg('ground_truth_topic', '/sim/waver/ground_truth',
             'True pose to log the error against; empty for none.'),
    ]

    encoder = Node(
        package='angy_localization',
        executable='encoder_node',
        name='waver_encoder_node',
        output='screen',
        parameters=[odometry_params, sim_time,
                    {'joint_states_topic': LaunchConfiguration('joint_states_topic')}],
    )
    odometry = Node(
        package='angy_localization',
        executable='odometry_node',
        name='waver_odometry_node',
        output='screen',
        parameters=[odometry_params, sim_time, {'imu_topic': LaunchConfiguration('imu_topic')}],
    )
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[sim_time, {'yaml_filename': LaunchConfiguration('map')}],
    )
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            LaunchConfiguration('amcl_params'),
            sim_time,
            {
                'initial_pose.x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
                'initial_pose.y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
                'initial_pose.yaw': ParameterValue(LaunchConfiguration('initial_yaw'), value_type=float),
            },
        ],
    )
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[sim_time, {'autostart': True, 'node_names': ['map_server', 'amcl']}],
    )
    pose = Node(
        package='angy_localization',
        executable='pose_node',
        name='localization_pose_node',
        output='screen',
        parameters=[sim_time, {'ground_truth_topic': LaunchConfiguration('ground_truth_topic')}],
    )

    return LaunchDescription([
        *args,
        _static_tf('lidar_link', '0.04', '0.0', '0.1135'),
        _static_tf('imu_link', '-0.0093', '-0.0098', '0.0750'),
        encoder,
        odometry,
        map_server,
        amcl,
        lifecycle,
        pose,
    ])
