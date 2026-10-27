# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""The Microduck's walking policy, without ROS: what it observes and what its answer means.

Pollen Robotics' `velstand.onnx` takes 61 numbers and gives 14, fifty times a
second. The 61, in the order it was trained on (Pollen's `duck-control/src/obs.rs`):

    0..3    gyro, rad/s, in the trunk IMU's frame
    3..6    gravity's direction in that frame, a unit vector
    6..20   each joint's angle less its home angle, in `JOINTS` order
    20..34  each joint's rate
    34..48  the network's previous output, unscaled
    48..51  the twist asked for: forward, sideways, turn
    51..61  head and body pose commands, zero: the nominal stance

The 14 are offsets from home: target = home + action_scale x output. The
simulator's own `policy` drive (`microduck`) does exactly this in
the page; this is the same arithmetic on the far side of rosbridge.
"""

import numpy as np

JOINTS = [
    'left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
    'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll',
    'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle',
]

# The pose the network's zero stands in, radians; Pollen's DEFAULT_POSITION
# without the mouth, which no policy drives.
HOME = np.array([
    0.0, -0.0873, -0.4579, -0.0049, 0.4530,
    0.3491, 0.3491, 0.0, 0.0,
    0.0, 0.0873, 0.4579, 0.0049, -0.4530,
])

OBSERVATION_LENGTH = 61
COMMAND_PADDING = 10

# The command ranges it was trained on (microduck_rl, velocity env): outside
# them it is guessing.
MAX_FORWARD = 0.4
MAX_SIDEWAYS = 0.3
MAX_TURN = 1.0


def gravity_in(orientation):
    """World down, (0, 0, -1), in the frame `orientation` (x, y, z, w) turns the world into."""
    x, y, z, w = orientation
    return np.array([-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y))])


def clamp_command(forward, sideways, turn):
    """The twist, held inside what the network was trained to follow."""
    return (
        float(np.clip(forward, -MAX_FORWARD, MAX_FORWARD)),
        float(np.clip(sideways, -MAX_SIDEWAYS, MAX_SIDEWAYS)),
        float(np.clip(turn, -MAX_TURN, MAX_TURN)),
    )


class Policy:
    """One robot's policy: the observation built, the network asked, the targets made.

    `run` is the network, observation in, 14 numbers out: an onnxruntime
    session in the node, anything of that shape in a test.
    """

    def __init__(self, run, action_scale=1.0):
        self.run = run
        self.action_scale = action_scale
        self.last_action = None

    def step(self, gyro, orientation, positions, velocities, command):
        """Joint targets, in `JOINTS` order, from what was just measured.

        `positions` and `velocities` are by joint name. The first call seeds
        the previous action from where the joints are, the action that would
        have put them there, as Pollen's runtime does when a policy takes
        over a pose it did not command.
        """
        q = np.array([positions[name] for name in JOINTS])
        if self.last_action is None:
            self.last_action = (q - HOME) / self.action_scale
        observation = self.observe(gyro, orientation, q, np.array([velocities[name] for name in JOINTS]), command)
        action = np.asarray(self.run(observation), dtype=np.float64).reshape(-1)
        if action.shape != (len(JOINTS),):
            raise ValueError(f'the network gave {action.size} numbers for {len(JOINTS)} joints')
        self.last_action = action
        return HOME + self.action_scale * action

    def observe(self, gyro, orientation, q, qd, command):
        observation = np.concatenate([
            np.asarray(gyro, dtype=np.float64),
            gravity_in(orientation),
            q - HOME,
            qd,
            self.last_action,
            np.asarray(command, dtype=np.float64),
            np.zeros(COMMAND_PADDING),
        ]).astype(np.float32)
        assert observation.shape == (OBSERVATION_LENGTH,)
        return observation.reshape(1, OBSERVATION_LENGTH)
