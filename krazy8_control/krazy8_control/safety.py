"""The safety node's maths, with no ROS: one function per trigger. Each takes arrays (one row per drone) and returns
None when it is quiet, or (indices of the drones involved, worst value, limit) when it fires. Lengths in m, angles in
rad, times in s."""

import itertools

import numpy as np
from krazy8_core.geometry import radial_distance, signed_distance


def over(values, limit):
    """The entries of `values` above `limit`: (indices, largest, limit), or None."""
    idx = np.flatnonzero(values > limit)  # NaN (no data) is never above
    return (idx, float(values[idx].max()), limit) if len(idx) else None


def under(values, limit):
    """The entries of `values` below `limit`: (indices, smallest, limit), or None."""
    idx = np.flatnonzero(values < limit)
    return (idx, float(values[idx].min()), limit) if len(idx) else None


def wall_hit(points, window, half_thickness, window_radius, drone_radius, margin):
    """A drone's body touches the wall: the gap from its centre to the wall's solid (the slab minus the window
    opening; negative inside it) is below drone_radius - margin."""
    gap = np.maximum(
        np.abs(signed_distance(points, window)) - half_thickness, window_radius - radial_distance(points, window)
    )
    return under(gap, drone_radius - margin)


def left_room(points, room_min, room_max, margin):
    """A drone's centre is more than `margin` outside the room box."""
    outside = np.maximum(np.asarray(room_min) - points, points - np.asarray(room_max)).max(axis=1)
    return over(outside, margin)


def pose_lost(ages, timeout):
    """No pose for more than `timeout` s; `ages` is the time since the last pose of each drone."""
    return over(ages, timeout)


def too_close(points, min_separation):
    """Two drones' centres are closer than `min_separation`; the indices are the drones of the pairs that are."""
    pairs = list(itertools.combinations(range(len(points)), 2))
    distance = np.array([np.linalg.norm(points[a] - points[b]) for a, b in pairs])
    hit = under(distance, min_separation)
    return None if hit is None else (np.unique([pairs[k] for k in hit[0]]), hit[1], min_separation)


def tracking_error(points, setpoints, max_error):
    """A drone is farther than `max_error` from its setpoint (NaN rows: no setpoint, never fires)."""
    return over(np.linalg.norm(points - setpoints, axis=1), max_error)


def tilt(quats, max_tilt):
    """A drone's body z axis is more than `max_tilt` from the world z axis; `quats` are x, y, z, w."""
    x, y = quats[:, 0], quats[:, 1]
    return over(np.arccos(np.clip(1 - 2 * (x**2 + y**2), -1, 1)), max_tilt)
