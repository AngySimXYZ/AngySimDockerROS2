# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
#
# The EAV24 driver node, on the simulator's clock. The car's numbers come
# from a parameters file kept with the car's private package, never in this
# repository (repo_scripts/launch_eav24.sh passes it):
#
#     ros2 launch angy_eav24 eav24.launch.py vehicle_params:=/tmp/eav24_vehicle.params.yaml
#
# When the script is over the node writes its results and exits, and with
# it this launch (exit_when_done:=false keeps it, and rosbridge, up).

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _arg(name: str, default: str, description: str) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(name, default_value=default, description=description)


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument(
            'vehicle_params',
            description='Parameters file with the car\'s numbers (wheel radius, mass, ...).',
        ),
        _arg('use_sim_time', 'true', 'Honor /clock published by the simulator.'),
        _arg('output_dir', '/tmp/angy_eav24', 'Where samples.csv and summary.json go.'),
        _arg('ground_friction', '0.0',
             'The ground friction of the engine in use (Rapier 0.85, MuJoCo 1.0), '
             'reported beside the friction used; 0 when not given.'),
        _arg('wait_timeout_s', '0.0', 'Give up after this long without the car; 0 waits.'),
        _arg('exit_when_done', 'true', 'Exit, and end this launch, when the script is over.'),
    ]

    node = Node(
        package='angy_eav24',
        executable='maneuver_node',
        name='eav24_maneuvers',
        output='screen',
        parameters=[
            LaunchConfiguration('vehicle_params'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'output_dir': LaunchConfiguration('output_dir'),
                # Typed so that ground_friction:=1 or wait_timeout_s:=180 reach
                # the node as the doubles it declares, not as integers.
                'ground_friction': ParameterValue(
                    LaunchConfiguration('ground_friction'), value_type=float),
                'wait_timeout_s': ParameterValue(
                    LaunchConfiguration('wait_timeout_s'), value_type=float),
                'exit_when_done': LaunchConfiguration('exit_when_done'),
            },
        ],
    )

    end_with_node = RegisterEventHandler(
        OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason='script over'))],
        ),
        condition=IfCondition(LaunchConfiguration('exit_when_done')),
    )

    return LaunchDescription([*args, node, end_with_node])
