"""Every rule of the assignment, checked on every sample of a plan.

check_plan never raises and never repairs: it returns the violations and the caller rejects the plan.
A rule that fails on several samples gives one violation: the worst sample.
"""

from dataclasses import dataclass
from itertools import combinations

import numpy as np

from .geometry import radial_distance, signed_distance


@dataclass
class Violation:
    rule: str  # room, min_height, wall, speed, accel, separation, formation_band, downwash
    who: tuple  # (drone,) or (drone, drone)
    t: float  # time of the worst sample
    value: float  # what was measured there (room: m inside the room shrunk by room_margin, negative: outside it; wall: distance to the window axis)


def check_plan(plan, window, p) -> list:
    """All violations of the plan (empty list: it passes)."""
    out = []

    def report(rule, who, margin, value):
        """margin < 0 means violated; keep the worst sample."""
        i = np.argmin(margin)
        if margin[i] < -p.tol:
            out.append(Violation(rule, who, float(plan.t[i]), float(value[i])))

    slab = p.wall_thickness / 2 + p.wall_clearance
    in_formation = np.isin(plan.label, ("formation", "hold"))
    for i, x in enumerate(plan.pos):
        room = np.minimum(x - (p.room_min + p.room_margin), (p.room_max - p.room_margin) - x).min(axis=1)
        report("room", (i,), room, room)
        report("min_height", (i,), x[:, 2] - p.min_height, x[:, 2])
        r = radial_distance(x, window)
        inside = np.abs(signed_distance(x, window)) < slab - p.tol
        report("wall", (i,), np.where(inside, p.window_radius - p.drone_radius - r, np.inf), r)
        speed, accel = np.linalg.norm(plan.vel[i], axis=1), np.linalg.norm(plan.acc[i], axis=1)
        report("speed", (i,), p.max_speed - speed, speed)
        report("accel", (i,), p.max_accel - accel, accel)

    for i, j in combinations(range(len(plan.pos)), 2):
        diff = plan.pos[i] - plan.pos[j]
        d = np.linalg.norm(diff, axis=1)
        report("separation", (i, j), d - p.min_separation, d)
        band = np.minimum(d - p.formation_min, p.formation_max - d)
        report("formation_band", (i, j), np.where(in_formation, band, np.inf), d)
        horizontal = np.linalg.norm(diff[:, :2], axis=1)
        report(
            "downwash",
            (i, j),
            np.where(np.abs(diff[:, 2]) > p.downwash_dz, horizontal - p.downwash_radius, np.inf),
            horizontal,
        )
    return out
