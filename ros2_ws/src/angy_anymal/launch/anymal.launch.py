# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# The ANYmal gait node alone: /cmd_vel in, /anymal/joint_commands out.
# `rosbridge_anymal.launch.py` adds the bridge the simulator connects to.
#
#     ros2 launch angy_anymal anymal.launch.py step_height:=0.08

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _arg(name: str, default: str, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def generate_launch_description() -> LaunchDescription:
    args = [
        _arg('use_sim_time', 'true', 'Honor /clock published by the simulator.'),
        _arg('urdf_path',
             os.path.join(get_package_share_directory('angy_anymal'), 'urdf', 'anymal.urdf'),
             'ANYmal C URDF the legs are read from; a copy of the one the simulator loads.'),
        _arg('cmd_vel_topic', '/cmd_vel', 'Twist topic to walk to.'),
        _arg('joint_commands_topic', '/anymal/joint_commands',
             'JointState topic the joint positions are published on.'),
        _arg('rate_hz', '50.0', 'Joint command publish rate (Hz).'),
        _arg('period', '0.4', 'Seconds per stride.'),
        _arg('duty_factor', '0.6', 'Fraction of the stride a foot is down.'),
        _arg('step_height', '0.1', 'How high a swinging foot rises (m).'),
        _arg('max_linear_velocity', '0.6', 'Forward and backward speed clamp (m/s).'),
        _arg('max_angular_velocity', '1.0', 'Turn rate clamp (rad/s).'),
        _arg('cmd_timeout_sec', '0.5', 'Stand still after this long without /cmd_vel (s).'),
        _arg('joint_states_topic', '/joint_states',
             'JointState topic the simulator measures the joints on; read to stand it up.'),
        _arg('joint_states_timeout_sec', '2.0',
             'Stand up without the measured joints if none arrive in this long (s).'),
        _arg('gather_time', '1.5', 'Seconds to fold the legs under the body.'),
        _arg('rise_time', '1.5', 'Seconds to push the body up to the stance.'),
        _arg('tuck_height', '-0.15', 'Foot height below the base while folded (m).'),
    ]
    node = Node(
        package='angy_anymal',
        executable='anymal_gait',
        name='anymal_gait',
        output='screen',
        parameters=[{a.name: LaunchConfiguration(a.name)} for a in args],
    )
    return LaunchDescription([*args, node])
