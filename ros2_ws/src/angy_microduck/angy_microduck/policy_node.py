# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""Walk the Microduck with its trained policy: IMU, joints and twist in, joint positions out.

Subscribes to `imu_topic` (sensor_msgs/msg/Imu, the trunk IMU the simulator
reads), `joint_states_topic` (sensor_msgs/msg/JointState, the joints it
measures) and `cmd_vel_topic` (geometry_msgs/msg/Twist, its keyboard), and
fifty times a second asks Pollen Robotics' `velstand.onnx`, through
onnxruntime, where the fourteen joints should go; publishes that on
`joint_commands_topic` (sensor_msgs/msg/JointState, positions only), which the
simulator's servos follow. All the control is here: the simulator only
measures, and obeys.

Nothing is published until the IMU and the joints have both been heard from,
and nothing while either has gone quiet for `sensor_timeout_sec`: the
simulator's watchdog then lets the servos go and the robot falls, as it does
when this node stops, rather than walking on readings that are no longer
true. A twist older than `cmd_timeout_sec` counts as none, so it stands still
if the page goes away. A clock that jumps back (the scenario restarted) starts
it over.

On simulation time by default (`use_sim_time`), the /clock the simulator
publishes: paused, everything pauses with it.
"""

import os

try:
    import onnxruntime
except ImportError as missing:
    raise SystemExit(
        'angy_microduck needs onnxruntime, which ROS Humble does not ship. Once, in the container:\n'
        '  docker exec -u root ros2_ui_container bash -c '
        '"apt update && apt install -y python3-pip && pip3 install --no-deps onnxruntime==1.23.2"\n'
        'or rebuild the image, whose Dockerfile installs it.') from missing
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from angy_microduck.policy import JOINTS, OBSERVATION_LENGTH, Policy, clamp_command

# Pollen Robotics' velstand.onnx, copied into this package (policies/): the
# network the simulator runs in microduck.json.
DEFAULT_POLICY = os.path.join(get_package_share_directory('angy_microduck'), 'policies', 'velstand.onnx')


class MicroduckPolicyNode(Node):

    def __init__(self):
        super().__init__('microduck_policy')
        self.declare_parameter('policy_path', DEFAULT_POLICY)
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('joint_commands_topic', '/microduck/joint_commands')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('action_scale', 1.0)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('sensor_timeout_sec', 0.2)

        def param(name):
            return self.get_parameter(name).value

        policy_path = param('policy_path')
        session = onnxruntime.InferenceSession(policy_path, providers=['CPUExecutionProvider'])
        inputs, outputs = session.get_inputs(), session.get_outputs()
        if len(inputs) != 1 or inputs[0].shape[-1] != OBSERVATION_LENGTH or outputs[0].shape[-1] != len(JOINTS):
            raise RuntimeError(
                f'{policy_path} is not a {OBSERVATION_LENGTH}-in, {len(JOINTS)}-out feed-forward policy: '
                f'inputs {[(i.name, i.shape) for i in inputs]}, outputs {[(o.name, o.shape) for o in outputs]}')
        input_name, output_name = inputs[0].name, outputs[0].name
        self.run = lambda observation: session.run([output_name], {input_name: observation})[0]
        self.action_scale = float(param('action_scale'))
        self.cmd_timeout = float(param('cmd_timeout_sec'))
        self.sensor_timeout = float(param('sensor_timeout_sec'))

        self.command = (0.0, 0.0, 0.0)
        self.last_cmd = None
        self.last_tick = None
        self.start_over()

        self.publisher = self.create_publisher(JointState, param('joint_commands_topic'), 10)
        self.create_subscription(Imu, param('imu_topic'), self.on_imu, 10)
        self.create_subscription(JointState, param('joint_states_topic'), self.on_joint_states, 10)
        self.create_subscription(Twist, param('cmd_vel_topic'), self.on_cmd_vel, 10)
        self.create_timer(1.0 / float(param('rate_hz')), self.on_tick)
        self.get_logger().info(
            f'walking the Microduck with {policy_path} at {param("rate_hz")} Hz: '
            f'{param("imu_topic")}, {param("joint_states_topic")} and {param("cmd_vel_topic")} in, '
            f'{param("joint_commands_topic")} out; waiting for the IMU and the joints')

    def start_over(self):
        """Nothing heard yet, and a policy that will seed itself from the first joints it sees."""
        self.policy = Policy(self.run, self.action_scale)
        self.imu = None
        self.joints = None
        self.running = False

    def on_imu(self, msg):
        w, q = msg.angular_velocity, msg.orientation
        self.imu = ((w.x, w.y, w.z), (q.x, q.y, q.z, q.w), self.get_clock().now())

    def on_joint_states(self, msg):
        velocities = msg.velocity if len(msg.velocity) == len(msg.name) else [0.0] * len(msg.name)
        self.joints = (dict(zip(msg.name, msg.position)), dict(zip(msg.name, velocities)), self.get_clock().now())

    def on_cmd_vel(self, msg):
        self.command = clamp_command(msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def on_tick(self):
        now = self.get_clock().now()
        if self.last_tick is not None and now < self.last_tick:
            # The clock went back: the scenario restarted, and the robot with it.
            self.get_logger().info('simulation restarted: waiting for the IMU and the joints again')
            self.start_over()
        self.last_tick = now
        if self.imu is None or self.joints is None:
            return
        gyro, orientation, imu_at = self.imu
        positions, velocities, joints_at = self.joints
        quiet = max(now - imu_at, now - joints_at).nanoseconds * 1e-9
        if quiet > self.sensor_timeout:
            if self.running:
                self.get_logger().warn(f'no IMU or joints for {quiet:.2f} s: letting the robot go')
                self.start_over()
            return
        if not all(name in positions for name in JOINTS):
            missing = [name for name in JOINTS if name not in positions]
            self.get_logger().warn(f'joint states without {missing}: not the Microduck', throttle_duration_sec=5.0)
            return
        if not self.running:
            self.running = True
            self.get_logger().info('the IMU and the joints are in: walking')

        fresh = self.last_cmd is not None and (now - self.last_cmd).nanoseconds * 1e-9 <= self.cmd_timeout
        targets = self.policy.step(gyro, orientation, positions, velocities, self.command if fresh else (0.0, 0.0, 0.0))

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = JOINTS
        msg.position = [float(t) for t in targets]
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MicroduckPolicyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C, or the launch stopping it: an ordinary way to end.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
