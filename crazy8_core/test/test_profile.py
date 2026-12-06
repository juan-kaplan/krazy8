import numpy as np

from crazy8_core.profile import duration, leg_progress, min_jerk


def test_leg_starts_and_ends_at_rest(params):
    s = leg_progress(2.0, params)
    v = np.gradient(s, params.plan_dt)
    assert s[0] == 0 and s[-1] == 1
    assert abs(v[0]) < 1e-2 and abs(v[-1]) < 1e-2
    assert np.all(np.diff(s) >= 0)


def test_peak_accel_is_under_max_accel_on_a_short_leg(params):
    length = 0.5  # short: the acceleration rule is the one that sets the time
    assert duration(length, params) > length * params.seconds_per_metre
    s = leg_progress(length, params)
    acc = np.gradient(np.gradient(length * s, params.plan_dt), params.plan_dt)
    assert np.abs(acc).max() <= params.max_accel


def test_long_leg_is_set_by_seconds_per_metre(params):
    assert duration(4.0, params) == 4.0 * params.seconds_per_metre


def test_min_jerk_clips():
    assert min_jerk(-1) == 0 and min_jerk(2) == 1 and min_jerk(0.5) == 0.5
