import numpy as np
import pytest
from krazy8_control.follow import lag, rate_from_lag, sample, scale, segments, slew

DT = 0.02


def line(n=201):
    """A drone path along x, from 0 to 2 m in 4 s, standing still at both ends."""
    t = np.arange(n) * DT
    return np.stack([2 * (3 * (t / 4) ** 2 - 2 * (t / 4) ** 3), 0 * t, 0 * t + 1], axis=1)


def test_segments_split_at_the_hold_run():
    labels = ["assemble"] * 3 + ["hold"] * 4 + ["disassemble"] * 3
    assert segments(labels, "hold") == ((0, 3), (3, 6), (6, 9))


def test_segments_need_one_hold_run():
    with pytest.raises(ValueError):
        segments(["a", "hold", "a", "hold", "a"], "hold")
    with pytest.raises(ValueError):
        segments(["a", "b"], "hold")


def test_sample_interpolates_and_clamps():
    array = np.arange(5.0)[None, :, None] * np.ones((2, 5, 3))
    assert np.allclose(sample(array, 0.03, DT), 1.5)
    assert np.allclose(sample(array, 99.0, DT), 4.0)  # past the end: the last sample
    assert np.allclose(sample(array, -1.0, DT), 0.0)


def test_lag_is_zero_on_the_reference_and_positive_behind():
    path = line()
    tau = 2.0
    on = sample(path[None], tau, DT)[0]
    assert abs(lag(path, DT, tau, on, 1.0)) <= DT
    behind = sample(path[None], tau - 0.5, DT)[0]
    assert lag(path, DT, tau, behind, 1.0) == pytest.approx(0.5, abs=DT)
    ahead = sample(path[None], tau + 0.3, DT)[0]
    assert lag(path, DT, tau, ahead, 1.0) == pytest.approx(-0.3, abs=DT)


def test_lag_is_limited_by_the_window():
    path = line()
    far_behind = sample(path[None], 0.5, DT)[0]
    assert lag(path, DT, 3.0, far_behind, 0.4) <= 0.4 + DT


def test_lag_of_a_drone_at_rest_while_the_plan_stands_still_is_zero():
    path = np.repeat([[0.0, 0.0, 1.0]], 100, axis=0)  # a hold
    assert lag(path, DT, 1.0, path[0], 0.5) == pytest.approx(0.0, abs=DT)


def test_rate_from_lag_is_a_ramp():
    args = (0.2, 0.6, 0.3)
    assert rate_from_lag(-1.0, *args) == 1.0
    assert rate_from_lag(0.2, *args) == 1.0
    assert rate_from_lag(0.4, *args) == pytest.approx(0.65)
    assert rate_from_lag(0.6, *args) == pytest.approx(0.3)
    assert rate_from_lag(5.0, *args) == 0.3


def test_slew_limits_the_step_in_both_directions():
    assert slew(1.0, 0.2, 0.1) == pytest.approx(0.9)
    assert slew(0.5, 1.0, 0.1) == pytest.approx(0.6)
    assert slew(0.95, 1.0, 0.1) == 1.0


def test_scale_is_the_derivative_of_the_slowed_reference():
    """Fly p(tau) with tau' = s(t) and s' constant: the scaled velocity and acceleration are the derivatives of p(tau(t))."""
    p = lambda tau: np.array([np.sin(tau), np.cos(tau), 0.0])  # noqa: E731
    v = lambda tau: np.array([np.cos(tau), -np.sin(tau), 0.0])  # noqa: E731
    a = lambda tau: -p(tau)  # noqa: E731
    h, s0, s_dot, t0 = 1e-3, 0.8, -0.2, 0.5
    tau = lambda t: 1.0 + s0 * (t - t0) + s_dot * (t - t0) ** 2 / 2  # noqa: E731
    q = lambda t: p(tau(t))  # noqa: E731
    v_num = (q(t0 + h) - q(t0 - h)) / (2 * h)
    a_num = (q(t0 + h) - 2 * q(t0) + q(t0 - h)) / h ** 2
    v_out, a_out = scale(v(1.0), a(1.0), s0, s_dot)
    assert np.allclose(v_out, v_num, atol=1e-6)
    assert np.allclose(a_out, a_num, atol=1e-4)
