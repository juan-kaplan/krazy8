"""Where each drone sits around the group centre, and how the formation turns into the line for the window.

Offsets are in the world frame (they do not turn with the direction of travel); the formation only turns by
`formation_yaw`. One drone: a point. Two: a pair `formation_side` apart. Three: an equilateral triangle. All
slots are at the same height, so no drone is below another.

Through the window the drones fly in a line along the horizontal part of the wall normal, `line_spacing` apart,
the drone furthest along the direction of travel first (nearest the window). The offsets go from triangle to
line with weight w in [0, 1] (the quintic smoothstep, so acceleration stays continuous), driven by the metres
flown along a leg. Ordering the line by the triangle's own projection keeps every pair's distance above
a*b / sqrt(a^2 + b^2) during the blend (a, b: the pair's distance in triangle and in line).
"""

import numpy as np

from .profile import min_jerk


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


def blend(progress, length, mode, p):
    """Weight of the line offsets after `progress` metres of a leg of the given length.

    mode: None (triangle all along), 'in' (line forms over the last min(break_radius, length) metres),
    'out' (line dissolves over the first ones), 'cross' (line all along).
    """
    if mode is None:
        return np.zeros_like(progress)
    if mode == "cross":
        return np.ones_like(progress)
    m = min(p.break_radius, length)
    if m == 0:
        return np.full_like(progress, float(mode == "in"))
    if mode == "in":
        return min_jerk((progress - (length - m)) / m)
    return 1 - min_jerk(progress / m)
