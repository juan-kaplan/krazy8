import numpy as np

from krazy8_core.profile import duration, min_jerk


def test_min_jerk_ends_at_rest():
    tau = np.linspace(0, 1, 1001)
    s = min_jerk(tau)
    v = np.gradient(s, tau)
    assert s[0] == 0 and s[-1] == 1 and np.all(np.diff(s) >= 0)
    assert abs(v[0]) < 1e-2 and abs(v[-1]) < 1e-2


def test_min_jerk_clips():
    assert min_jerk(-1) == 0 and min_jerk(2) == 1 and min_jerk(0.5) == 0.5


def test_short_leg_is_set_by_max_accel_and_long_leg_by_seconds_per_metre(params):
    short, long = 0.2, 4.0
    assert duration(short, params) > short * params.seconds_per_metre
    assert np.isclose(5.7735 * short / duration(short, params) ** 2, params.max_accel, rtol=1e-3)
    assert duration(long, params) == long * params.seconds_per_metre
