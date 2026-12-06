"""The whole mission as sampled trajectories, one per drone.

Frame: world, z up. Every leg is rest to rest and straight for each drone, with the minimum-jerk timing of
profile.py, so the plan is stationary between legs.

    assemble -> [formation -> morph -> cross -> morph -> formation] -> hold -> [same back] -> disassemble

The bracket is only there when the group centre starts and ends on different sides of the wall: the group goes to
a point on the window axis, runs along the axis while each drone flies straight to its place in the line (`morph`),
crosses through the window centre as a line to the other side, and dissolves the line the same way. The line is
formed at the approach point, `approach_distance` from the wall plane (the group centre; the lead drone is
`line_spacing` ahead of it). Without a crossing the bracket is a single `formation` leg.

Velocity and acceleration are np.gradient of the sampled positions (np.gradient is central, so the plan is
self-consistent at its own sample rate, which is what the checks and the follower see).

Assumptions (the course does not say): the goal is one point for the whole group, which holds at goal + slots;
the group is on one side of the wall (judged by its centroid).
"""

from dataclasses import dataclass
from itertools import permutations

import numpy as np

from .formation import line_offsets, slots
from .geometry import horizontal_normal, side
from .profile import leg_progress


@dataclass
class Plan:
    t: np.ndarray      # (M,) seconds
    pos: np.ndarray    # (N, M, 3)
    vel: np.ndarray
    acc: np.ndarray
    label: np.ndarray  # (M,) assemble, formation, morph, cross, hold, disassemble


def make_plan(starts, origins, goal, window, p) -> Plan:
    """Plan from the hover points after takeoff (`starts`, first samples exactly) to above the origins."""
    starts, origins, goal = (np.asarray(x, float) for x in (starts, origins, goal))
    n = len(starts)
    if origins.shape != starts.shape or goal.shape != (3,):
        raise ValueError("starts and origins must be (N, 3) and goal (3,)")
    up = np.array([0.0, 0.0, p.takeoff_height])
    c0, home = starts.mean(axis=0), (origins + up).mean(axis=0)
    tri = slots(n, p)
    # Slot of each drone: the assignment that moves the drones least, so the assemble paths do not cross.
    best = min(permutations(range(n)), key=lambda q: ((starts - c0 - tri[list(q)]) ** 2).sum())
    tri = tri[list(best)]

    pieces = [_each_leg(starts, c0 + tri, "assemble", p)]
    pieces += _route(c0, goal, tri, window, p)
    pieces.append(_hold(goal + tri, p))
    pieces += _route(goal, home, tri, window, p)
    pieces.append(_each_leg(home + tri, origins + up, "disassemble", p))

    # The first sample of a leg is the last of the previous one.
    pos = np.concatenate([pieces[0][0]] + [q[:, 1:] for q, _ in pieces[1:]], axis=1)
    label = np.concatenate([pieces[0][1]] + [lab[1:] for _, lab in pieces[1:]])
    t = np.arange(pos.shape[1]) * p.plan_dt
    vel = np.gradient(pos, p.plan_dt, axis=1)
    return Plan(t, pos, vel, np.gradient(vel, p.plan_dt, axis=1), label)


def _slowed(length, build, p):
    """Build a leg from its progress samples, build(s) -> (pos, label), slowing it until the limits hold.

    The duration rule only knows the centre's length; a formation changing shape adds speed and acceleration,
    so the leg is measured and stretched in time (speed ~ 1/T, acceleration ~ 1/T^2) until it fits.
    """
    slow = 1.0
    while True:
        pos, label = build(leg_progress(length, p, slow))
        vel = np.gradient(pos, p.plan_dt, axis=1)
        acc = np.gradient(vel, p.plan_dt, axis=1)
        ratio = max(np.linalg.norm(vel, axis=2).max() / p.max_speed, np.sqrt(np.linalg.norm(acc, axis=2).max() / p.max_accel))
        if ratio <= 1:
            return pos, label
        slow *= max(ratio, 1.05)  # at least 5%, so rounding to whole samples cannot stall the loop


def _each_leg(a, b, label, p):
    """Every drone straight from a[i] to b[i], all with the duration of the longest."""
    def build(s):
        s = s[None, :, None]
        return (1 - s) * a[:, None, :] + s * b[:, None, :], np.full(s.size, label)
    return _slowed(np.linalg.norm(b - a, axis=1).max(), build, p)


def _hold(slot_points, p):
    """Stand still at the slot points for hold_time."""
    n = max(1, int(np.ceil(p.hold_time / p.plan_dt)))
    return np.repeat(slot_points[:, None, :], n + 1, axis=1), np.full(n + 1, "hold")


def _route(c0, c1, tri, window, p):
    """Legs taking the group centre from c0 to c1, through the window if they are on different sides.

    The group first goes to a point on the window axis out of the wall slab, then runs along the axis. There each
    drone flies straight to its place in the line (`morph`), so the drones are at most a triangle's radius off the
    axis whatever the direction the group came from. The run is at least as long as any drone's shift along the
    axis, so no drone has to move backwards to join the line.
    """
    s0 = side(c0, window)
    if s0 == side(c1, window):
        return [_each_leg(c0 + tri, c1 + tri, "formation", p)]
    d = -s0 * horizontal_normal(window)  # direction of travel through the window
    line = line_offsets(tri, d, p)
    reach = max(np.linalg.norm(line, axis=1).max(), np.linalg.norm(tri, axis=1).max())
    clear = p.wall_thickness / 2 + p.wall_clearance + reach  # centre distance at which the whole group is out of the slab
    a = p.approach_distance  # centre distance to the wall plane where the line is formed
    if np.linalg.norm(tri, axis=1).max() > p.window_radius - p.drone_radius:
        a = max(a, clear)  # the triangle does not fit through the window, so the line must be formed before the slab
    run = max(p.break_radius, np.abs((line - tri) @ d).max())  # length of the morph run along the axis
    near, far = (window.center + x * window.normal for x in (s0 * a, -s0 * a))
    before, after = (window.center + x * window.normal for x in (s0 * max(a + run, clear), -s0 * max(a + run, clear)))
    return [_each_leg(c0 + tri, before + tri, "formation", p),
            _each_leg(before + tri, near + line, "morph", p),
            _each_leg(near + line, far + line, "cross", p),
            _each_leg(far + line, after + tri, "morph", p),
            _each_leg(after + tri, c1 + tri, "formation", p)]
