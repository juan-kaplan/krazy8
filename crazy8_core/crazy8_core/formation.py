"""Where each drone sits around the group centre, and how the formation turns into the line for the window.

Offsets are in the world frame (they do not turn with the direction of travel); the formation only turns by
`formation_yaw`. One drone: a point. Two: a pair `formation_side` apart. Three: an equilateral triangle. All
slots are at the same height, so no drone is below another.

Through the window the drones fly in a line along the horizontal part of the wall normal, `line_spacing` apart,
the drone furthest along the direction of travel first (nearest the window). Each drone goes from its slot to its
place in the line on a straight minimum-jerk leg, so the offsets interpolate linearly. Ordering the line by the
triangle's own projection keeps every pair's distance above a*b / sqrt(a^2 + b^2) on the way (a, b: the pair's
distance in triangle and in line).
"""

import numpy as np


def slots(n, p):
    """Slot offsets (n, 3) around the group centre."""
    if n not in (1, 2, 3):
        raise ValueError(f"formations are for 1, 2 or 3 drones, not {n}")
    r = 0.0 if n == 1 else p.formation_side / (2 * np.sin(np.pi / n))  # circumradius of the regular polygon
    angle = p.formation_yaw + np.pi / 2 + 2 * np.pi * np.arange(n) / n
    return np.stack([r * np.cos(angle), r * np.sin(angle), np.zeros(n)], axis=1)


def line_offsets(tri, d, p):
    """Line offsets (n, 3) along unit direction d, centred on the group centre, the drone furthest along d first."""
    rank = np.argsort(np.argsort(-(tri @ d)))  # 0 = lead
    return (((len(tri) - 1) / 2 - rank) * p.line_spacing)[:, None] * d
