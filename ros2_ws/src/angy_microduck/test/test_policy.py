# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""The policy's arithmetic without ROS, and the real network when onnxruntime is installed."""

import math
import os

import numpy as np
import pytest

from angy_microduck.policy import HOME, JOINTS, Policy, clamp_command, gravity_in

POLICY_PATH = os.path.join(os.path.dirname(__file__), '..', 'policies', 'velstand.onnx')

ROLLED = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))  # a quarter turn about x


def at_home(offset=0.0):
    return {name: float(HOME[i]) + offset for i, name in enumerate(JOINTS)}


class Recorder:
    """A network that answers `answer` and keeps what it was shown."""

    def __init__(self, answer):
        self.answer = answer
        self.seen = []

    def __call__(self, observation):
        self.seen.append(observation.copy())
        return np.asarray(self.answer, dtype=np.float32).reshape(1, -1)


def test_observes_in_the_order_it_was_trained_on():
    net = Recorder(np.zeros(14))
    velocities = {name: float(i) for i, name in enumerate(JOINTS)}
    Policy(net, action_scale=0.5).step((0.1, 0.2, 0.3), ROLLED, at_home(0.1), velocities, (0.3, 0.0, -0.5))
    o = net.seen[0]
    assert o.shape == (1, 61) and o.dtype == np.float32
    o = o[0]
    assert o[0:3] == pytest.approx([0.1, 0.2, 0.3])
    assert o[3:6] == pytest.approx([0.0, -1.0, 0.0], abs=1e-6)  # rolled onto its side: down is its -y
    assert o[6:20] == pytest.approx([0.1] * 14)
    assert o[20:34] == pytest.approx(list(range(14)))
    assert o[34:48] == pytest.approx([0.2] * 14)  # never commanded: the action that would put it there
    assert o[48:51] == pytest.approx([0.3, 0.0, -0.5])
    assert list(o[51:]) == [0.0] * 10


def test_targets_home_plus_scaled_output_and_feeds_the_output_back():
    net = Recorder(np.full(14, 0.2))
    policy = Policy(net, action_scale=0.5)
    still = {name: 0.0 for name in JOINTS}
    targets = policy.step((0, 0, 0), (0, 0, 0, 1), at_home(), still, (0, 0, 0))
    assert targets == pytest.approx(HOME + 0.1)
    policy.step((0, 0, 0), (0, 0, 0, 1), at_home(), still, (0, 0, 0))
    assert net.seen[1][0, 34:48] == pytest.approx([0.2] * 14)


def test_refuses_an_answer_of_the_wrong_width():
    with pytest.raises(ValueError, match='gave 13 numbers for 14 joints'):
        Policy(Recorder(np.zeros(13))).step((0, 0, 0), (0, 0, 0, 1), at_home(), at_home(), (0, 0, 0))


def test_gravity_upright_and_commands_kept_in_the_trained_range():
    assert gravity_in((0, 0, 0, 1)) == pytest.approx([0, 0, -1])
    assert clamp_command(1.0, -1.0, 5.0) == (0.4, -0.3, 1.0)


def test_the_shipped_network_answers_as_onnxruntime_web_does_in_the_page():
    onnxruntime = pytest.importorskip('onnxruntime')
    session = onnxruntime.InferenceSession(POLICY_PATH, providers=['CPUExecutionProvider'])
    observation = np.zeros((1, 61), np.float32)
    observation[0, 5] = -1.0  # upright, still, at home
    action = session.run(None, {'obs': observation})[0][0]
    # The same file, the same numbers the simulator's own test reads from it.
    assert action[:3] == pytest.approx([-0.0197, -0.0415, 0.0206], abs=1e-4)
