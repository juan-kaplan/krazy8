"""Minimum-jerk motion along a straight segment, rest to rest.

Position moves as p(tau) = a + s(tau) (b - a) with tau = t / T in [0, 1] and s = 10 tau^3 - 15 tau^4 + 6 tau^5:
zero velocity and acceleration at both ends. The same quintic is the smoothstep the formation uses to blend.
Its peak speed is 1.875 L / T and its peak acceleration 10/sqrt(3) L / T^2 (at tau = 0.5 -+ 0.5/sqrt(3)).
"""

import numpy as np

MIN_JERK_PEAK_ACCEL = 10 / np.sqrt(3)  # 5.7735


def min_jerk(tau):
    """Quintic smoothstep s(tau); tau is clipped to [0, 1]."""
    tau = np.clip(tau, 0.0, 1.0)
    return tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)


def duration(length, p):
    """Leg time: the speed limit (seconds_per_metre) or the one keeping the peak acceleration under max_accel."""
    return max(length * p.seconds_per_metre, np.sqrt(MIN_JERK_PEAK_ACCEL * length / p.max_accel))


def leg_progress(length, p, slow=1.0):
    """s at every sample of a rest-to-rest leg: 0 at the first, 1 at the last. T = slow * duration, rounded up."""
    n = max(1, int(np.ceil(slow * duration(length, p) / p.plan_dt)))
    return min_jerk(np.linspace(0.0, 1.0, n + 1))
