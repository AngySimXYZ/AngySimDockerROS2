# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""A trot for ANYmal C: a twist in, twelve joint positions out.

Pure Python and no ROS, so it is tested without a graph. The same gait the
simulator's own `legged` drive runs (`leggedDrive.ts`, `trotGait.ts`,
`legKinematics.ts`), line for line, so a robot walked from here and one
walked in the page take the same steps:

  - the legs are read from the URDF, fixed joints included, so each foot
    lands where the description says it does;
  - diagonal legs move together; on the ground a foot slides back under the
    base at the speed asked for, in the air it swings forward on an arc;
  - each foot's target is solved to joint angles by damped least squares on
    the leg's own Jacobian, starting from the last solution.

Open loop: nothing here reads how the body is actually moving.
"""

import math
import xml.etree.ElementTree as ET

# The legs, root first, and where each is in the stride: a trot moves the
# diagonals together, LF with RH and RF with LH.
ANYMAL_LEGS = (
    ('LF', 0.0),
    ('RF', 0.5),
    ('LH', 0.5),
    ('RH', 0.0),
)

# The pose it stands in, radians: knees bent toward each other, the base
# about half a metre up. ETH's legged_gym stands ANYmal C the same way.
ANYMAL_STANCE = {
    'LF_HAA': 0.0, 'LF_HFE': 0.4, 'LF_KFE': -0.8,
    'RF_HAA': 0.0, 'RF_HFE': 0.4, 'RF_KFE': -0.8,
    'LH_HAA': 0.0, 'LH_HFE': -0.4, 'LH_KFE': 0.8,
    'RH_HAA': 0.0, 'RH_HFE': -0.4, 'RH_KFE': 0.8,
}

# How fast the asked-for twist is reached. The keyboard asks for full speed
# the instant a key goes down; a stride sized for 0.5 m/s laid over one sized
# for zero would move every foot half a step in one tick.
MAX_LINEAR_ACCELERATION = 1.0  # m/s^2
MAX_ANGULAR_ACCELERATION = 2.0  # rad/s^2

# Below this the eased twist is nothing.
AT_REST = 1e-6

IK_TOLERANCE = 1e-5  # m
IK_MAX_ITERATIONS = 20
IK_DAMPING = 1e-3
# How far one iteration may go. A gait asks for millimetres a tick and never
# meets these; they keep a far target from flinging a knee the other way.
IK_MAX_REACH = 0.05  # m
IK_MAX_TURN = 0.3  # rad


# ----- small 3D algebra -----------------------------------------------------

def _rpy(r, p, y):
    """URDF's fixed-axis roll, pitch, yaw: Rz(y) Ry(p) Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _axis_angle(axis, angle):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (c + x * x * t, x * y * t - z * s, x * z * t + y * s),
        (y * x * t + z * s, c + y * y * t, y * z * t - x * s),
        (z * x * t - y * s, z * y * t + x * s, c + z * z * t),
    )


def _mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _mat_vec(a, v):
    return tuple(a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] for i in range(3))


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


# ----- the URDF, as far as a leg needs it ----------------------------------

class _Joint:
    def __init__(self, element):
        self.name = element.get('name')
        self.type = element.get('type')
        self.parent = element.find('parent').get('link')
        self.child = element.find('child').get('link')
        origin = element.find('origin')
        xyz = origin.get('xyz') if origin is not None else None
        rpy = origin.get('rpy') if origin is not None else None
        self.xyz = tuple(float(v) for v in (xyz or '0 0 0').split())
        self.rotation = _rpy(*(float(v) for v in (rpy or '0 0 0').split()))
        axis = element.find('axis')
        self.axis = tuple(float(v) for v in axis.get('xyz').split()) if axis is not None else (1.0, 0.0, 0.0)
        limit = element.find('limit')
        if limit is not None and self.type in ('revolute', 'prismatic'):
            self.limits = (float(limit.get('lower')), float(limit.get('upper')))
        else:
            self.limits = None


def read_joints(urdf_xml):
    """Every joint in a URDF document, and its root link."""
    root = ET.fromstring(urdf_xml)
    joints = [_Joint(e) for e in root.findall('joint')]
    children = {j.child for j in joints}
    links = [link.get('name') for link in root.findall('link')]
    roots = [name for name in links if name not in children]
    if len(roots) != 1:
        raise ValueError(f'URDF must have exactly one root link, found {roots}')
    return joints, roots[0]


class LegChain:
    """The joints from the root link to one foot, and which three move."""

    def __init__(self, joints, root_link, foot_link, actuated):
        by_child = {j.child: j for j in joints}
        chain = []
        link = foot_link
        while link != root_link:
            joint = by_child.get(link)
            if joint is None:
                raise ValueError(f'leg: "{foot_link}" is not connected to the root link "{root_link}"')
            chain.insert(0, joint)
            link = joint.parent
        names = [j.name for j in chain]
        for name in actuated:
            if name not in names:
                raise ValueError(f'leg: joint "{name}" is not between "{foot_link}" and the root')
            if next(j for j in chain if j.name == name).type == 'fixed':
                raise ValueError(f'leg: joint "{name}" is fixed')
        self.joints = chain
        self.actuated = [next(j for j in chain if j.name == name) for name in actuated]
        self.slot = [actuated.index(j.name) if j.name in actuated else -1 for j in chain]

    def walk(self, q):
        """The foot, and each actuated joint's axis and origin, in the root frame."""
        position = (0.0, 0.0, 0.0)
        rotation = _IDENTITY
        axes = [None] * len(self.actuated)
        for joint, slot in zip(self.joints, self.slot):
            position = _add(position, _mat_vec(rotation, joint.xyz))
            rotation = _mat_mul(rotation, joint.rotation)
            if slot < 0:
                continue
            axes[slot] = (_mat_vec(rotation, joint.axis), position, joint.type == 'prismatic')
            if joint.type == 'prismatic':
                position = _add(position, _mat_vec(rotation, tuple(a * q[slot] for a in joint.axis)))
            else:
                rotation = _mat_mul(rotation, _axis_angle(joint.axis, q[slot]))
        return position, axes

    def foot(self, q):
        return self.walk(q)[0]


def solve_leg_ik(chain, target, seed):
    """The joint positions that put the foot at `target`, starting from `seed`.

    Damped least squares, each joint kept in its limits. Starting from the
    last solution keeps the knee on the side it is bent to.
    """
    q = list(seed)
    for _ in range(IK_MAX_ITERATIONS):
        foot, axes = chain.walk(q)
        gap = _sub(target, foot)
        distance = math.sqrt(gap[0] ** 2 + gap[1] ** 2 + gap[2] ** 2)
        if distance < IK_TOLERANCE:
            break
        scale = min(1.0, IK_MAX_REACH / distance)
        e = (gap[0] * scale, gap[1] * scale, gap[2] * scale)
        columns = [axis if prismatic else _cross(axis, _sub(foot, origin)) for axis, origin, prismatic in axes]
        step = _damped_least_squares(columns, e, IK_DAMPING)
        biggest = max(abs(s) for s in step)
        shorten = min(1.0, IK_MAX_TURN / biggest) if biggest > 0 else 1.0
        for i, joint in enumerate(chain.actuated):
            value = q[i] + step[i] * shorten
            if joint.limits is not None:
                value = min(joint.limits[1], max(joint.limits[0], value))
            q[i] = value
    return q


def _damped_least_squares(columns, e, damping):
    """dq = J^T (J J^T + l^2 I)^-1 e, with J given by its columns."""
    l2 = damping * damping

    def total(f):
        return sum(f(c) for c in columns)

    xx = total(lambda c: c[0] * c[0]) + l2
    xy = total(lambda c: c[0] * c[1])
    xz = total(lambda c: c[0] * c[2])
    yy = total(lambda c: c[1] * c[1]) + l2
    yz = total(lambda c: c[1] * c[2])
    zz = total(lambda c: c[2] * c[2]) + l2
    cxx = yy * zz - yz * yz
    cxy = xz * yz - xy * zz
    cxz = xy * yz - xz * yy
    cyy = xx * zz - xz * xz
    cyz = xy * xz - xx * yz
    czz = xx * yy - xy * xy
    det = xx * cxx + xy * cxy + xz * cxz
    w = (
        (cxx * e[0] + cxy * e[1] + cxz * e[2]) / det,
        (cxy * e[0] + cyy * e[1] + cyz * e[2]) / det,
        (cxz * e[0] + cyz * e[1] + czz * e[2]) / det,
    )
    return [c[0] * w[0] + c[1] * w[1] + c[2] * w[2] for c in columns]


# ----- the stride -----------------------------------------------------------

def foot_target(nominal, phase, linear, angular, lift, period, duty_factor, step_height):
    """Where one foot should be, in the base frame, at `phase` of its stride.

    Down (phase < duty_factor): slides back from half a stride ahead to half
    a stride behind, at the speed the base is asked to move at that foot.
    Up: returns forward on a raised arc. The two meet end to end.
    """
    stance_time = duty_factor * period
    dx = (linear - angular * nominal[1]) * stance_time
    dy = angular * nominal[0] * stance_time
    p = phase - math.floor(phase)
    if p < duty_factor:
        along = 0.5 - p / duty_factor
        return (nominal[0] + dx * along, nominal[1] + dy * along, nominal[2])
    s = (p - duty_factor) / (1.0 - duty_factor)
    along = -0.5 + (1.0 - math.cos(math.pi * s)) / 2.0
    return (
        nominal[0] + dx * along,
        nominal[1] + dy * along,
        nominal[2] + step_height * lift * math.sin(math.pi * s),
    )


def _approach(current, target, stride):
    if abs(target - current) <= stride:
        return target
    return current + math.copysign(stride, target - current)


class _Leg:
    def __init__(self, chain, joints, stance, phase):
        self.chain = chain
        self.joints = joints
        self.stance = [stance[j] for j in joints]
        self.q = list(self.stance)
        self.nominal = chain.foot(self.q)
        self.phase = phase
        self.swinging = False
        self.lift = 0.0


class TrotGait:
    """The stride clock, the eased twist, and the twelve joint targets.

    A foot decides whether to step at lift-off and keeps to it until it
    lands, so an arc is never cut short. It steps if the robot has moved
    within the last stride: walking, every foot steps; told to stop, every
    foot takes one more step and lands under the stance; standing, none lift.
    """

    def __init__(self, urdf_xml, period=0.4, duty_factor=0.6, step_height=0.1,
                 legs=ANYMAL_LEGS, stance=ANYMAL_STANCE):
        if period <= 0:
            raise ValueError('period must be > 0')
        if not 0 < duty_factor < 1:
            raise ValueError('duty_factor must be between 0 and 1')
        joints, root = read_joints(urdf_xml)
        self.period = period
        self.duty_factor = duty_factor
        self.step_height = step_height
        self.legs = []
        for name, phase in legs:
            names = [f'{name}_HAA', f'{name}_HFE', f'{name}_KFE']
            chain = LegChain(joints, root, f'{name}_FOOT', names)
            self.legs.append(_Leg(chain, names, stance, phase))
        self.clock = 0.0
        self.linear = 0.0
        self.angular = 0.0
        self.still = math.inf

    @property
    def joint_names(self):
        return [name for leg in self.legs for name in leg.joints]

    def step(self, linear, angular, dt):
        """Joint positions for this tick, `dt` seconds after the last, in `joint_names` order."""
        self.linear = _approach(self.linear, linear, MAX_LINEAR_ACCELERATION * dt)
        self.angular = _approach(self.angular, angular, MAX_ANGULAR_ACCELERATION * dt)
        moving = abs(self.linear) > AT_REST or abs(self.angular) > AT_REST
        self.still = 0.0 if moving else self.still + dt
        self.clock = (self.clock + dt / self.period) % 1.0
        positions = []
        for leg in self.legs:
            phase = self.clock + leg.phase
            swinging = phase - math.floor(phase) >= self.duty_factor
            if swinging and not leg.swinging:
                leg.lift = 1.0 if self.still < self.period else 0.0
            leg.swinging = swinging
            target = foot_target(leg.nominal, phase, self.linear, self.angular, leg.lift,
                                 self.period, self.duty_factor, self.step_height)
            leg.q = solve_leg_ik(leg.chain, target, leg.q)
            positions.extend(leg.q)
        return positions


# ----- standing up ----------------------------------------------------------

TAU = 2.0 * math.pi


def _ease(u):
    """0 to 1 with zero speed at both ends."""
    u = min(1.0, max(0.0, u))
    return (1.0 - math.cos(math.pi * u)) / 2.0


class StandUp:
    """From the floor, or from the air, to the stance.

    A robot with nothing holding its joints does not fall into a tidy heap.
    ANYmal's knees and hips have six turns of travel and its legs do not
    collide with each other, so on the floor a knee can sit almost a whole
    turn past where it started and a foot can end up above the body.
    Commanding the stance from there swings every leg through the floor at
    once and rolls the robot over; so this goes in two moves:

      gather  every joint eases from where it is to a tuck, the feet under
              the hips and close to the body;
      rise    the feet are pushed straight down under the hips, solved by
              IK, until the body is at its stance height.

    Where it is: `measured`, the joints the robot reports, when there are
    any. Then the tuck is reached the short way round, the tuck plus
    whichever whole turns are nearest, and those turns are kept afterwards
    (`offsets`, by joint name): the joint is where it is, and every later
    target for it carries the same turns, so nothing ever asks a joint to
    unwind. A joint whose limits do not span a turn gets none.

    Without a measurement it starts from the stance, reading nothing. That
    stands ANYmal up from the air and from the floor too, measured under
    Rapier, but not when started while the robot is still falling, about
    0.4 to 0.5 s after Start, where it can roll it onto its back.
    """

    def __init__(self, gait, measured=None, gather_time=1.5, rise_time=1.5, tuck_height=-0.15):
        if gather_time <= 0 or rise_time <= 0:
            raise ValueError('gather_time and rise_time must be > 0')
        self.gather_time = gather_time
        self.rise_time = rise_time
        self.tuck_height = tuck_height
        self.t = 0.0
        self._legs = []
        for leg in gait.legs:
            nominal = leg.chain.foot(leg.stance)
            tuck = solve_leg_ik(leg.chain, (nominal[0], nominal[1], tuck_height), leg.stance)
            start = list(leg.stance) if measured is None else [measured[j] for j in leg.joints]
            turns = []
            for joint, q0, q_tuck in zip(leg.chain.actuated, start, tuck):
                k = round((q0 - q_tuck) / TAU)
                target = q_tuck + k * TAU
                limits = joint.limits
                fits = limits is None or limits[0] <= target <= limits[1]
                turns.append(k * TAU if fits else 0.0)
            self._legs.append({'leg': leg, 'nominal': nominal, 'tuck': tuck,
                               'start': start, 'turns': turns, 'q': list(tuck)})

    @property
    def duration(self):
        return self.gather_time + self.rise_time

    @property
    def offsets(self):
        return {j: turn for entry in self._legs
                for j, turn in zip(entry['leg'].joints, entry['turns'])}

    def step(self, dt):
        """Joint positions for this tick, in the gait's order; None once standing."""
        self.t += dt
        if self.t >= self.duration:
            return None
        positions = []
        for entry in self._legs:
            if self.t < self.gather_time:
                s = _ease(self.t / self.gather_time)
                positions.extend(
                    q0 + (q_tuck + turn - q0) * s
                    for q0, q_tuck, turn in zip(entry['start'], entry['tuck'], entry['turns']))
            else:
                s = _ease((self.t - self.gather_time) / self.rise_time)
                nominal = entry['nominal']
                z = self.tuck_height + (nominal[2] - self.tuck_height) * s
                entry['q'] = solve_leg_ik(entry['leg'].chain, (nominal[0], nominal[1], z), entry['q'])
                positions.extend(q + turn for q, turn in zip(entry['q'], entry['turns']))
        return positions
