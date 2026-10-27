# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""The gait without ROS, against the URDF the simulator loads."""

import math
import os

import pytest

from angy_anymal.gait import ANYMAL_STANCE, TAU, LegChain, StandUp, TrotGait, foot_target, read_joints, solve_leg_ik

URDF_PATH = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'anymal.urdf')


@pytest.fixture(scope='module')
def urdf():
    with open(URDF_PATH, encoding='utf-8') as f:
        return f.read()


def leg(urdf, name):
    joints, root = read_joints(urdf)
    return LegChain(joints, root, f'{name}_FOOT', [f'{name}_HAA', f'{name}_HFE', f'{name}_KFE'])


def stance_of(name):
    return [ANYMAL_STANCE[f'{name}_{j}'] for j in ('HAA', 'HFE', 'KFE')]


def test_stands_with_feet_about_054_m_below_the_base(urdf):
    for name in ('LF', 'RF', 'LH', 'RH'):
        x, y, z = leg(urdf, name).foot(stance_of(name))
        assert z == pytest.approx(-0.54, abs=0.01)
        assert math.copysign(1, x) == (1 if name.endswith('F') else -1)
        assert math.copysign(1, y) == (1 if name.startswith('L') else -1)


def test_ik_reaches_points_across_a_stride_on_the_same_knee_branch(urdf):
    for name in ('LF', 'RF', 'LH', 'RH'):
        chain = leg(urdf, name)
        stance = stance_of(name)
        home = chain.foot(stance)
        for dx, dy, dz in ((0.1, 0, 0), (-0.1, 0, 0), (0, 0.05, 0.08), (0.06, -0.04, 0.05)):
            target = (home[0] + dx, home[1] + dy, home[2] + dz)
            q = solve_leg_ik(chain, target, stance)
            reached = chain.foot(q)
            assert math.dist(reached, target) < 1e-4
            assert math.copysign(1, q[2]) == math.copysign(1, stance[2])


def test_a_foot_never_jumps_at_touchdown_or_lift_off():
    home = (0.46, 0.3, -0.54)
    for phase in (0.6, 1.0):
        before = foot_target(home, phase - 1e-9, 0.5, 0.0, 1.0, 0.4, 0.6, 0.1)
        after = foot_target(home, phase + 1e-9, 0.5, 0.0, 1.0, 0.4, 0.6, 0.1)
        assert math.dist(before, after) < 1e-6


def test_stands_in_its_stance_when_asked_for_nothing(urdf):
    gait = TrotGait(urdf)
    for _ in range(50):
        positions = gait.step(0.0, 0.0, 1 / 50)
    for name, position in zip(gait.joint_names, positions):
        assert position == pytest.approx(ANYMAL_STANCE[name], abs=1e-4)


def test_walks_and_comes_back_to_the_stance_without_a_joint_jumping(urdf):
    gait = TrotGait(urdf)
    dt = 1 / 1000
    last = gait.step(0.0, 0.0, dt)
    biggest = moved = 0.0
    for tick in range(5000):
        commanded = 0.5 if 500 <= tick < 3500 else 0.0
        positions = gait.step(commanded, 0.3 if commanded else 0.0, dt)
        biggest = max(biggest, max(abs(a - b) for a, b in zip(positions, last)))
        moved = max(moved, max(abs(p - ANYMAL_STANCE[n]) for n, p in zip(gait.joint_names, positions)))
        last = positions
    assert moved > 0.2
    assert biggest < 0.02
    for name, position in zip(gait.joint_names, last):
        assert position == pytest.approx(ANYMAL_STANCE[name], abs=1e-3)


def test_refuses_a_urdf_without_the_legs():
    urdf = '<robot name="r"><link name="base"/></robot>'
    with pytest.raises(ValueError, match='not connected'):
        TrotGait(urdf)


# How ANYmal lay after three seconds with nothing holding its joints, measured
# under Rapier: two knees nearly a turn past where they started.
COLLAPSED = {
    'LF_HAA': 0.16, 'LF_HFE': 1.79, 'LF_KFE': -5.66,
    'RF_HAA': 0.7, 'RF_HFE': 3.21, 'RF_KFE': -2.87,
    'LH_HAA': 0.32, 'LH_HFE': -1.46, 'LH_KFE': 2.63,
    'RH_HAA': 0.7, 'RH_HFE': -1.76, 'RH_KFE': -6.2,
}


def run_stand_up(gait, stand_up, dt=1 / 1000):
    first = stand_up.step(dt)
    last, biggest = first, 0.0
    while True:
        positions = stand_up.step(dt)
        if positions is None:
            return first, last, biggest
        biggest = max(biggest, max(abs(a - b) for a, b in zip(positions, last)))
        last = positions


def test_stand_up_starts_where_the_legs_are_and_never_jumps(urdf):
    gait = TrotGait(urdf)
    stand_up = StandUp(gait, COLLAPSED)
    first, last, biggest = run_stand_up(gait, stand_up)
    for name, position in zip(gait.joint_names, first):
        assert position == pytest.approx(COLLAPSED[name], abs=1e-3)
    assert biggest < 0.02
    # It ends in the stance, each joint by the turns it was nearest to.
    for name, position in zip(gait.joint_names, last):
        assert position == pytest.approx(ANYMAL_STANCE[name] + stand_up.offsets[name], abs=1e-3)


def test_stand_up_takes_the_short_way_round_and_keeps_the_turns(urdf):
    offsets = StandUp(TrotGait(urdf), COLLAPSED).offsets
    # Whole turns only, and none on a hip whose limits do not span one.
    assert all(abs(v / TAU - round(v / TAU)) < 1e-9 for v in offsets.values())
    assert all(offsets[f'{leg}_HAA'] == 0.0 for leg in ('LF', 'RF', 'LH', 'RH'))
    # The two knees that folded almost a turn are unwound by one, not swung back.
    assert offsets['LF_KFE'] == pytest.approx(-TAU)
    assert offsets['RH_KFE'] == pytest.approx(-TAU)


def test_stand_up_without_a_measurement_starts_at_the_stance_folds_and_rises(urdf):
    gait = TrotGait(urdf)
    stand_up = StandUp(gait)
    assert stand_up.duration == pytest.approx(3.0)
    assert set(stand_up.offsets.values()) == {0.0}
    first, last, biggest = run_stand_up(gait, stand_up)
    for name, position in zip(gait.joint_names, first):
        assert position == pytest.approx(ANYMAL_STANCE[name], abs=1e-3)
    assert biggest < 0.02
    for name, position in zip(gait.joint_names, last):
        assert position == pytest.approx(ANYMAL_STANCE[name], abs=1e-3)
