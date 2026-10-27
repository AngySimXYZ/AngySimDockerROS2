# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# The Microduck policy node alone: /imu, /joint_states and /cmd_vel in,
# /microduck/joint_commands out. `rosbridge_microduck.launch.py` adds the
# bridge the simulator connects to.
#
#     ros2 launch angy_microduck microduck.launch.py action_scale:=0.9

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _arg(name: str, default: str, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def generate_launch_description() -> LaunchDescription:
    args = [
        _arg('use_sim_time', 'true', 'Honor /clock published by the simulator.'),
        _arg('policy_path',
             os.path.join(get_package_share_directory('angy_microduck'), 'policies', 'velstand.onnx'),
             'The ONNX policy; a copy of the one the simulator runs in microduck.'),
        _arg('imu_topic', '/imu', 'Imu topic of the trunk IMU.'),
        _arg('joint_states_topic', '/joint_states', 'JointState topic the simulator measures the joints on.'),
        _arg('cmd_vel_topic', '/cmd_vel', 'Twist topic to walk to.'),
        _arg('joint_commands_topic', '/microduck/joint_commands',
             'JointState topic the joint positions are published on.'),
        _arg('rate_hz', '50.0', 'Policy rate (Hz): the rate it was trained at.'),
        _arg('action_scale', '1.0', 'Target = home + action_scale x output; Pollen\'s robot runs 0.9.'),
        _arg('cmd_timeout_sec', '0.5', 'Stand still after this long without /cmd_vel (s).'),
        _arg('sensor_timeout_sec', '0.2', 'Stop commanding after this long without the IMU or the joints (s).'),
    ]
    # The node is the robot's controller: when it ends, the launch ends, and
    # rosbridge with it, so the page sees the connection go instead of keeping
    # one that drives nothing.
    node = Node(
        package='angy_microduck',
        executable='microduck_policy',
        name='microduck_policy',
        output='screen',
        parameters=[{a.name: LaunchConfiguration(a.name)} for a in args],
        on_exit=Shutdown(reason='the Microduck policy node stopped'),
    )
    return LaunchDescription([*args, node])
