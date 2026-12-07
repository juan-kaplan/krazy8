"""The follower's maths, with no ROS: where the plan's segments are, how far behind the plan a drone is, how the
shared clock slows down for it, and what to stream when the clock is not at its nominal rate."""

import numpy as np


def segments(labels, hold_label):
    """(first, last) sample index of OUTBOUND, HOLD and RETURN: up to the first hold sample, the hold samples, the rest."""
    hold = np.flatnonzero(np.asarray(labels) == hold_label)
    if len(hold) == 0 or hold[-1] - hold[0] + 1 != len(hold):
        raise ValueError(f"the plan needs one run of '{hold_label}' samples")
    return (0, int(hold[0])), (int(hold[0]), int(hold[-1])), (int(hold[-1]), len(labels) - 1)


def sample(array, tau, dt):
    """`array` (N, M, 3) at plan time `tau` -> (N, 3), by linear interpolation between samples (tau is clamped)."""
    x = np.clip(tau / dt, 0.0, array.shape[1] - 1.0)
    i = min(int(x), array.shape[1] - 2)
    f = x - i
    return array[:, i] * (1 - f) + array[:, i + 1] * f


def lag(path, dt, tau, measured, window):
    """How far behind plan time `tau` a drone is: tau minus the time of the sample of `path` (M, 3) nearest to its
    `measured` position, looking only `window` s around tau. Negative when it is ahead. While the plan stands still
    every sample is equally near: the one closest to tau wins, so a drone at rest is not behind."""
    lo = max(0, int((tau - window) / dt))
    hi = min(len(path) - 1, int(np.ceil((tau + window) / dt)))
    distance = np.linalg.norm(path[lo:hi + 1] - measured, axis=1)
    nearest = lo + np.flatnonzero(distance == distance.min())
    return tau - dt * nearest[np.argmin(np.abs(nearest * dt - tau))]


def rate_from_lag(lag_value, lag_start, lag_full, min_rate):
    """Clock rate for the largest lag: 1 up to `lag_start`, falling in a straight line to `min_rate` at `lag_full`."""
    return float(np.interp(lag_value, [lag_start, lag_full], [1.0, min_rate]))


def slew(rate, target, max_step):
    """`rate` moved towards `target` by at most `max_step`."""
    return rate + float(np.clip(target - rate, -max_step, max_step))


def scale(velocity, acceleration, rate, rate_dot):
    """Velocity and acceleration to stream when the plan time runs at `rate` (d tau / dt) and the rate changes at
    `rate_dot`: p(tau(t)) gives v * s and a * s^2 + v * s'."""
    return velocity * rate, acceleration * rate ** 2 + velocity * rate_dot
