"""Minimum-jerk timing of a straight leg (docs/core.md)."""

import numpy as np

MIN_JERK_PEAK_ACCEL = 10 / np.sqrt(3)  # 5.7735


def min_jerk(tau):
    """s(tau); tau is clipped to [0, 1]."""
    tau = np.clip(tau, 0.0, 1.0)
    return tau**3 * (10 - 15 * tau + 6 * tau**2)


def duration(length, p):
    """Leg time: the speed limit (seconds_per_metre) or the one keeping the peak acceleration under max_accel.
    A first guess: overlapping legs add up, so the plan is measured afterwards and slowed if it needs it."""
    return max(length * p.seconds_per_metre, np.sqrt(MIN_JERK_PEAK_ACCEL * length / p.max_accel))
