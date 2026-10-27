# Copyright 2025 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Launch the angy_docking noisy_pose_node with `use_sim_time:=true`.
#
# The node subscribes to `pose_topic` (default /sim/ego/noisy_pose) and logs
# the received PoseWithCovarianceStamped from the docking-example.json scenario.
#
# Typical usage:
#
#     ros2 launch angy_docking docking.launch.py
#
# Override the topic if needed:
#
#     ros2 launch angy_docking docking.launch.py pose_topic:=/other/pose

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Honor /clock published by the simulator.',
        ),
        DeclareLaunchArgument(
            'pose_topic',
            default_value='/sim/ego/noisy_pose',
            description='PoseWithCovarianceStamped topic to subscribe to.',
        ),
    ]

    node = Node(
        package='angy_docking',
        executable='noisy_pose_node',
        name='angy_docking',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'pose_topic': LaunchConfiguration('pose_topic')},
        ],
    )

    return LaunchDescription([*args, node])
