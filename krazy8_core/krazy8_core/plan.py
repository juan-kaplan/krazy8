"""The whole mission as sampled trajectories, one per drone.

Frame: world, z up. A flight is a list of legs, each a shift of every drone (minimum jerk, profile.py). A leg starts
when the previous one has `leg_overlap` of the shorter of the two legs' times left, so the drones do not stop
between legs: a drone's position is its start plus the sum of its legs' progress, which keeps position, velocity and
acceleration continuous. The drones are at rest only at the start, during the hold and at the end.

    assemble -> [formation -> morph -> cross -> morph -> formation] -> hold -> [same back] -> disassemble

The bracket is only there when the group centre starts and ends on different sides of the wall: the group goes to
a point on the window axis, runs along the axis while each drone moves to its place in the line (`morph`), crosses
through the window centre as a line to the other side, and dissolves the line the same way. The line is formed at
the approach point, `approach_distance` from the wall plane (the group centre; the lead drone is `line_spacing`
ahead of it). Without a crossing the bracket is a single `formation` leg.

A sample is labelled `formation` only while the shape is settled: after every shape-changing leg so far has
finished and before the next one starts. Otherwise it has the label of the latest shape-changing leg started.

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
from .profile import duration, min_jerk


@dataclass
class Plan:
    t: np.ndarray  # (M,) seconds
    pos: np.ndarray  # (N, M, 3)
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

    outbound = [(c0 + tri, "assemble")] + _route(c0, goal, tri, window, p)
    back = _route(goal, home, tri, window, p) + [(origins + up, "disassemble")]
    pieces = [_fly(starts, outbound, p, arrival=True), _hold(goal + tri, p), _fly(goal + tri, back, p)]

    # The first sample of a leg is the last of the previous one.
    pos = np.concatenate([pieces[0][0]] + [q[:, 1:] for q, _ in pieces[1:]], axis=1)
    label = np.concatenate([pieces[0][1]] + [lab[1:] for _, lab in pieces[1:]])
    t = np.arange(pos.shape[1]) * p.plan_dt
    vel = np.gradient(pos, p.plan_dt, axis=1)
    return Plan(t, pos, vel, np.gradient(vel, p.plan_dt, axis=1), label)


def _fly(start, knots, p, arrival=False):
    """Positions (N, M, 3) and labels (M,) from `start` through the knots [(points (N, 3), label of the leg)].

    Legs overlap, so speeds add up and the duration rule (which only knows one leg) is not enough: the flight is
    measured and its times stretched (speed ~ 1/T, acceleration ~ 1/T^2) until the limits hold. The assemble and
    disassemble legs start from, or end at, drones that are close together: they take `assemble_slowdown` times
    longer, so the drones' tracking error there cannot bring them near each other; the morph legs take `morph_slowdown`
    times longer, so the error they leave when the line has become the formation again is small. With `arrival`, the last leg (the
    run into the goal, in formation) takes `arrival_slowdown` times longer: at full speed the drones brake hard and
    their tracking errors differ by more than the formation band.
    """
    legs, previous = [], start
    for x, label in knots:
        if np.linalg.norm(x - previous, axis=1).max() > p.tol:  # skip a knot we are already at
            legs.append((x - previous, label))
        previous = x
    if not legs:
        return start[:, None, :], np.array([knots[-1][1]])
    shifts = np.array([d for d, _ in legs])  # (K, N, 3)
    first_guess = np.array(
        [
            duration(np.linalg.norm(d, axis=1).max(), p)
            * (
                p.assemble_slowdown
                if name in ("assemble", "disassemble")
                else p.morph_slowdown
                if name == "morph"
                else 1.0
            )
            for d, name in legs
        ]
    )
    if arrival and legs[-1][1] == "formation":
        first_guess[-1] *= p.arrival_slowdown
    slow = 1.0
    while True:
        T = slow * first_guess
        t0 = np.concatenate([[0.0], np.cumsum(T[:-1] - p.leg_overlap * np.minimum(T[:-1], T[1:]))])
        t = np.arange(int(np.ceil((t0 + T).max() / p.plan_dt)) + 1) * p.plan_dt
        progress = np.array([min_jerk((t - a) / b) for a, b in zip(t0, T)])  # (K, M)
        pos = start[:, None, :] + np.einsum("km,knc->nmc", progress, shifts)
        vel = np.gradient(pos, p.plan_dt, axis=1)
        acc = np.gradient(vel, p.plan_dt, axis=1)
        ratio = max(
            np.linalg.norm(vel, axis=2).max() / p.max_speed, np.sqrt(np.linalg.norm(acc, axis=2).max() / p.max_accel)
        )
        if ratio <= 1:
            break
        slow *= max(ratio, 1.05)  # at least 5%, so rounding to whole samples cannot stall the loop
    label = np.full(len(t), "formation", dtype=object)
    for k, (_, name) in enumerate(legs):
        if name != "formation":
            label[t >= t0[k]] = name  # the latest shape-changing leg started, unless overwritten below
    for k, (_, name) in enumerate(legs):
        if name == "formation":
            settled = max([t0[j] + T[j] for j in range(k) if legs[j][1] != "formation"], default=0.0)
            later = [t0[j] for j in range(k + 1, len(legs)) if legs[j][1] != "formation"]
            label[(t >= max(t0[k], settled)) & (t < min(later, default=np.inf))] = "formation"
    return pos, label


def _hold(slot_points, p):
    """Stand still at the slot points for hold_time."""
    n = max(1, int(np.ceil(p.hold_time / p.plan_dt)))
    return np.repeat(slot_points[:, None, :], n + 1, axis=1), np.full(n + 1, "hold")


def _route(c0, c1, tri, window, p):
    """Knots taking the group centre from c0 to c1, through the window if they are on different sides.

    The group first goes to a point on the window axis out of the wall slab, then runs along the axis, where each
    drone moves to its place in the line (`morph`): the drones are at most a triangle's radius off the axis whatever
    the direction the group came from. The run is at least as long as any drone's shift along the axis, so no drone
    has to move backwards to join the line.
    """
    s0 = side(c0, window)
    if s0 == side(c1, window):
        return [(c1 + tri, "formation")]
    d = -s0 * horizontal_normal(window)  # direction of travel through the window
    line = line_offsets(tri, d, p)
    reach = max(np.linalg.norm(line, axis=1).max(), np.linalg.norm(tri, axis=1).max())
    clear = (
        p.wall_thickness / 2 + p.wall_clearance + reach
    )  # centre distance at which the whole group is out of the slab
    a = p.approach_distance  # centre distance to the wall plane where the line is formed
    if np.linalg.norm(tri, axis=1).max() > p.window_radius - p.drone_radius:
        a = max(a, clear)  # the triangle does not fit through the window, so the line must be formed before the slab
    run = max(p.break_radius, np.abs((line - tri) @ d).max())  # length of the morph run along the axis
    near, far = (window.center + x * window.normal for x in (s0 * a, -s0 * a))
    before, after = (window.center + x * window.normal for x in (s0 * max(a + run, clear), -s0 * max(a + run, clear)))
    return [
        (before + tri, "formation"),
        (near + line, "morph"),
        (far + line, "cross"),
        (after + tri, "morph"),
        (c1 + tri, "formation"),
    ]
