"""The window and the wall it is in.

The window pose (translation + quaternion x, y, z, w, world frame) gives the centre and a rotation. The wall
normal is the column of that rotation named by `window_normal_axis`. The wall plane goes through the centre
perpendicular to the normal; the window axis is the line through the centre along the normal. Functions take
points of shape (..., 3).
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class Window:
    center: np.ndarray  # (3,)
    normal: np.ndarray  # (3,) unit


def window_from_pose(center, quat, axis: str, min_horizontal: float) -> Window:
    """Window from a pose; ValueError if the wall is too far from vertical (its normal is not horizontal enough)."""
    q = np.asarray(quat, float)
    if np.linalg.norm(q) == 0:
        raise ValueError("window quaternion has zero length")
    x, y, z, w = q / np.linalg.norm(q)
    R = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    normal = R[:, "xyz".index(axis)]
    if np.linalg.norm(normal[:2]) < min_horizontal:
        raise ValueError(f"window normal {normal.round(3)} is not horizontal enough for a vertical wall")
    return Window(np.asarray(center, float), normal)


def horizontal_normal(w: Window) -> np.ndarray:
    """Unit horizontal part of the wall normal."""
    h = np.array([w.normal[0], w.normal[1], 0.0])
    return h / np.linalg.norm(h)


def signed_distance(p, w: Window):
    """Distance of p to the wall plane, positive on the side the normal points to."""
    return (np.asarray(p) - w.center) @ w.normal


def radial_distance(p, w: Window):
    """Distance of p to the window axis."""
    q = np.asarray(p) - w.center
    return np.linalg.norm(q - (q @ w.normal)[..., None] * w.normal, axis=-1)


def side(p, w: Window):
    """+1 on the side the normal points to, -1 on the other."""
    return np.where(signed_distance(p, w) >= 0, 1, -1)
