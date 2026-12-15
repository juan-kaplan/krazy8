"""Where each drone sits around the group centre, and the line for the window (docs/core.md)."""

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
