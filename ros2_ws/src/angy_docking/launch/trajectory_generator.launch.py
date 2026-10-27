# Copyright 2025 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# Launch the angy_docking candidate_trajectory_node with `use_sim_time:=true`.
#
# The node subscribes to /clock, /sim/ego/noisy_pose, and /goal_pose.
# It publishes three candidate Nav paths every N /clock ticks.
# It does not command velocity and does not move the vehicle.
#
# Typical usage:
#
#     ros2 launch angy_docking trajectory_generator.launch.py
#
# Override the tick cadence or topics when needed:
#
#     ros2 launch angy_docking trajectory_generator.launch.py \
#         publish_every_n_clock_ticks:=5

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
            description='PoseWithCovarianceStamped topic for current vehicle pose.',
        ),
        DeclareLaunchArgument(
            'goal_topic',
            default_value='/goal_pose',
            description='PoseStamped topic for the docking goal.',
        ),
        DeclareLaunchArgument(
            'publish_every_n_clock_ticks',
            default_value='10',
            description='Publish candidate paths once every N /clock messages.',
        ),
    ]

    node = Node(
        package='angy_docking',
        executable='candidate_trajectory_node',
        name='candidate_trajectory_generator',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'pose_topic': LaunchConfiguration('pose_topic')},
            {'goal_topic': LaunchConfiguration('goal_topic')},
            {'publish_every_n_clock_ticks': LaunchConfiguration('publish_every_n_clock_ticks')},
        ],
    )

    return LaunchDescription([*args, node])
