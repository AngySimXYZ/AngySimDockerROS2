# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""Walk ANYmal C from /cmd_vel: the twist in, twelve joint positions out.

Subscribes to `cmd_vel_topic` (geometry_msgs/msg/Twist), which the simulator
publishes from its keyboard, and to `joint_states_topic`
(sensor_msgs/msg/JointState), the joints the simulator measures; publishes
`joint_commands_topic` (sensor_msgs/msg/JointState, positions only) at
`rate_hz`, which the simulator's servos follow. All the control is here: the
simulator only measures, and obeys.

Three states, in order:

  waiting      nothing is published until the first joint states arrive, so
               the robot is never sent a pose from a guess when it need not be;
  standing up  from the measured joints, the legs fold under the body and push
               it up to the stance (`StandUp`), whether the robot was spawned
               in the air or has been lying on the floor;
  walking      the trot, to the last twist. A twist older than
               `cmd_timeout_sec` counts as none, so it stops and stands if the
               page goes away.

With no joint states after `joint_states_timeout_sec` it stands up without
them, from the stance, and says so. A clock that jumps back (the scenario
restarted) starts it over from waiting.

On simulation time by default (`use_sim_time`), the /clock the simulator
publishes: paused, everything pauses with it, and before Start nothing runs.
If this node stops, the simulator's servos let go after the scenario's
timeout and the robot falls, as a robot does when its controller stops.
"""

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

from angy_anymal.gait import StandUp, TrotGait

# The simulator's ANYmal C URDF, copied into this package (urdf/): the legs are
# read from the same description the simulator loads.
DEFAULT_URDF = os.path.join(get_package_share_directory('angy_anymal'), 'urdf', 'anymal.urdf')

WAITING = 'waiting'
STANDING_UP = 'standing up'
WALKING = 'walking'


class AnymalGaitNode(Node):

    def __init__(self):
        super().__init__('anymal_gait')
        self.declare_parameter('urdf_path', DEFAULT_URDF)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('joint_commands_topic', '/anymal/joint_commands')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('period', 0.4)
        self.declare_parameter('duty_factor', 0.6)
        self.declare_parameter('step_height', 0.1)
        self.declare_parameter('max_linear_velocity', 0.6)
        self.declare_parameter('max_angular_velocity', 1.0)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('joint_states_timeout_sec', 2.0)
        self.declare_parameter('gather_time', 1.5)
        self.declare_parameter('rise_time', 1.5)
        self.declare_parameter('tuck_height', -0.15)

        def param(name):
            return self.get_parameter(name).value

        urdf_path = param('urdf_path')
        with open(urdf_path, encoding='utf-8') as f:
            self.urdf = f.read()
        self.gait_options = {
            'period': float(param('period')),
            'duty_factor': float(param('duty_factor')),
            'step_height': float(param('step_height')),
        }
        self.stand_up_options = {
            'gather_time': float(param('gather_time')),
            'rise_time': float(param('rise_time')),
            'tuck_height': float(param('tuck_height')),
        }
        self.max_linear = float(param('max_linear_velocity'))
        self.max_angular = float(param('max_angular_velocity'))
        self.cmd_timeout = float(param('cmd_timeout_sec'))
        self.joint_states_timeout = float(param('joint_states_timeout_sec'))
        self.joint_states_topic = param('joint_states_topic')

        self.linear = 0.0
        self.angular = 0.0
        self.last_tick = None
        self.start_over()

        self.publisher = self.create_publisher(JointState, param('joint_commands_topic'), 10)
        self.create_subscription(Twist, param('cmd_vel_topic'), self.on_cmd_vel, 10)
        self.create_subscription(JointState, self.joint_states_topic, self.on_joint_states, 10)
        self.create_timer(1.0 / float(param('rate_hz')), self.on_tick)
        self.get_logger().info(
            f'walking ANYmal from {param("cmd_vel_topic")}, '
            f'publishing {param("joint_commands_topic")} at {param("rate_hz")} Hz '
            f'(URDF {urdf_path}); waiting for {self.joint_states_topic} to stand it up')

    def start_over(self):
        """Back to waiting, with a fresh stride, no turns carried and no twist remembered."""
        self.state = WAITING
        self.waited = 0.0
        self.measured = None
        self.last_cmd = None
        self.gait = TrotGait(self.urdf, **self.gait_options)
        self.stand_up = None
        self.offsets = {name: 0.0 for name in self.gait.joint_names}

    def on_cmd_vel(self, msg):
        self.linear = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        self.angular = max(-self.max_angular, min(self.max_angular, msg.angular.z))
        self.last_cmd = self.get_clock().now()

    def on_joint_states(self, msg):
        self.measured = dict(zip(msg.name, msg.position))

    def on_tick(self):
        now = self.get_clock().now()
        if self.last_tick is None:
            self.last_tick = now
            return
        dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt < 0.0:
            # The clock went back: the scenario restarted, and the robot with
            # it. What was measured and what was carried belong to the last one.
            self.get_logger().info('simulation restarted: standing the robot up again')
            self.start_over()
            return
        if dt == 0.0:
            return
        # A long pause is not a stride's worth of motion; take it as one tick.
        dt = min(dt, 0.1)

        if self.state == WAITING:
            names = self.gait.joint_names
            if self.measured is not None and all(n in self.measured for n in names):
                self.stand_up = StandUp(self.gait, self.measured, **self.stand_up_options)
                self.get_logger().info(f'standing up from the measured joints ({self.stand_up.duration:.1f} s)')
            else:
                self.waited += dt
                if self.waited < self.joint_states_timeout:
                    return
                self.stand_up = StandUp(self.gait, None, **self.stand_up_options)
                self.get_logger().warn(
                    f'no {self.joint_states_topic} after {self.joint_states_timeout:.1f} s: '
                    'standing up without knowing where the legs are')
            self.state = STANDING_UP

        if self.state == STANDING_UP:
            positions = self.stand_up.step(dt)
            if positions is not None:
                self.publish(now, positions)
                return
            self.offsets = self.stand_up.offsets
            self.stand_up = None
            self.state = WALKING
            self.get_logger().info('standing: walking from the twist')

        fresh = self.last_cmd is not None and (now - self.last_cmd).nanoseconds * 1e-9 <= self.cmd_timeout
        linear, angular = (self.linear, self.angular) if fresh else (0.0, 0.0)
        positions = self.gait.step(linear, angular, dt)
        self.publish(now, [p + self.offsets[n] for n, p in zip(self.gait.joint_names, positions)])

    def publish(self, now, positions):
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = self.gait.joint_names
        msg.position = positions
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AnymalGaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
