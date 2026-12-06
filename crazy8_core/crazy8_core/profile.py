"""Minimum-jerk timing of a straight leg.

A leg moves a drone by a shift d: p(t) = p0 + s(tau) d with tau = (t - t0) / T clipped to [0, 1] and
s = 10 tau^3 - 15 tau^4 + 6 tau^5. It starts and ends with zero velocity and acceleration; the peak speed is
1.875 L / T and the peak acceleration 10/sqrt(3) L / T^2 (L = |d|). Legs are added (see plan.py), so overlapping
legs give a motion that does not stop between them.
"""

import numpy as np

MIN_JERK_PEAK_ACCEL = 10 / np.sqrt(3)  # 5.7735


def min_jerk(tau):
    """s(tau); tau is clipped to [0, 1]."""
    tau = np.clip(tau, 0.0, 1.0)
    return tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)


def duration(length, p):
    """Leg time: the speed limit (seconds_per_metre) or the one keeping the peak acceleration under max_accel.
    A first guess: overlapping legs add up, so the plan is measured afterwards and slowed if it needs it."""
    return max(length * p.seconds_per_metre, np.sqrt(MIN_JERK_PEAK_ACCEL * length / p.max_accel))
