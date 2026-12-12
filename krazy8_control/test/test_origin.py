import numpy as np
from krazy8_control.origin import Origins, OriginFilter


def feed(f, seconds, rate=100.0, start=0.0, position=(1.0, -1.7, 0.06), noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    for k in range(int(seconds * rate)):
        f.add(start + k / rate, np.array(position) + noise * rng.standard_normal(3))


def test_still_drone_gives_the_mean_after_the_window():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 0.9)
    assert f.start is None  # not a whole window yet
    feed(f, 0.3, start=0.9, noise=0.0001)
    assert np.allclose(f.start, (1.0, -1.7, 0.06), atol=1e-3)


def test_start_is_home_in_the_first_still_period():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 1.5)
    assert np.array_equal(f.start, f.home)


def test_start_is_frozen_in_the_air_and_home_never_changes():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 1.5)
    taken = f.start.copy()
    feed(f, 3.0, start=1.5, position=(0.0, 0.0, 0.5))  # it took off and hovers
    assert np.array_equal(f.start, taken) and np.array_equal(f.home, taken)
    for k in range(100):  # climbing through the pad height: moving, no new start
        f.add(4.5 + k / 100, (1.0, -1.7, 0.06 + 0.5 * k / 100))
    assert np.array_equal(f.start, taken)


def test_start_follows_a_second_still_period_after_a_landing_but_home_stays():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 1.5)
    home = f.home.copy()
    feed(f, 2.0, start=1.5, position=(1.0, -1.7, 0.5))
    feed(f, 1.5, start=3.5, position=(1.04, -1.7, 0.06))  # landed 4 cm off
    assert np.allclose(f.start, (1.04, -1.7, 0.06), atol=1e-6)
    assert np.array_equal(f.home, home)


def test_moving_drone_gives_none_until_it_stops():
    f = OriginFilter(1.0, 0.003, 0.15)
    for k in range(200):
        f.add(k / 100, (0.01 * k / 100, 0.0, 0.06))  # 1 cm/s: 1 cm in the window
    assert f.start is None
    feed(f, 1.5, start=2.0, position=(0.02, 0.0, 0.06))
    assert np.allclose(f.start, (0.02, 0.0, 0.06), atol=0.003)


def test_drone_in_the_air_gives_none():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 3.0, position=(0.0, 0.0, 0.57))
    assert f.start is None


def test_missing_pose_gives_none():
    o = Origins(["cf1", "cf2"], 1.0, 0.003, 0.15)
    for k in range(200):
        o.add("cf1", k / 100, (0.0, 0.0, 0.06))  # cf2 never sends one
    assert o.get("cf1") is not None and o.get("cf2") is None and o.home("cf2") is None


def test_gap_in_the_poses_restarts_the_window():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 0.5)
    feed(f, 0.4, start=5.0)  # 4.5 s later: the old samples fall out of the window
    assert f.start is None


def test_start_not_updated_while_a_gap_keeps_the_window_short():
    f = OriginFilter(1.0, 0.003, 0.15)
    feed(f, 1.5)
    feed(f, 0.9, start=5.0, position=(1.04, -1.7, 0.06))  # a gap, then less than a window
    assert np.allclose(f.start, (1.0, -1.7, 0.06), atol=1e-6)
