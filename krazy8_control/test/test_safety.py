import numpy as np
import pytest
from krazy8_control.safety import left_room, pose_lost, tilt, too_close, tracking_error, wall_hit
from krazy8_core.geometry import Window

WALL = Window(center=np.array([0.0, 0.0, 1.0]), normal=np.array([1.0, 0.0, 0.0]))  # wall plane x = 0
WALL_ARGS = (WALL, 0.05, 0.30, 0.07, 0.0)  # half thickness, window radius, drone radius, margin


def points(*rows):
    return np.array(rows, float)


def test_wall_quiet_in_front_of_it_and_in_the_window():
    assert wall_hit(points([-0.5, 1.0, 1.0], [0.0, 0.0, 1.0], [0.0, 0.1, 1.1]), *WALL_ARGS) is None


def test_wall_fires_when_the_body_touches_the_slab_outside_the_window():
    just_in = 0.05 + 0.07 - 0.001  # centre this far from the plane: the body overlaps the slab
    idx, value, limit = wall_hit(points([-just_in, 1.0, 1.0], [-0.5, 0.0, 1.0]), *WALL_ARGS)
    assert list(idx) == [0] and limit == 0.07 and value == pytest.approx(0.07 - 0.001)
    assert wall_hit(points([-(0.05 + 0.07 + 0.001), 1.0, 1.0]), *WALL_ARGS) is None


def test_wall_fires_on_the_rim_of_the_window():
    # in the slab, with the centre 0.25 m from the axis: the body (0.07) reaches past the 0.30 m opening
    assert wall_hit(points([0.0, 0.25, 1.0]), *WALL_ARGS) is not None
    assert wall_hit(points([0.0, 0.22, 1.0]), *WALL_ARGS) is None


def test_wall_margin_makes_it_more_lenient_or_stricter():
    p = points([-0.15, 1.0, 1.0])  # gap 0.10: quiet with the body alone
    assert wall_hit(p, WALL, 0.05, 0.30, 0.07, 0.0) is None
    assert wall_hit(p, WALL, 0.05, 0.30, 0.07, -0.05) is not None


def test_room_fires_just_outside_and_is_quiet_inside_the_margin():
    lo, hi = [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]
    assert (
        left_room(points([-2.0, 0.0, 1.0], [2.05, 0.0, 1.0]), lo, hi, 0.10) is None
    )  # on the edge, and inside the margin
    idx, value, limit = left_room(points([0.0, 0.0, 1.0], [0.0, -2.11, 1.0], [0.0, 0.0, 2.2]), lo, hi, 0.10)
    assert list(idx) == [1, 2] and value == pytest.approx(0.2) and limit == 0.10


def test_pose_lost_fires_past_the_timeout():
    assert pose_lost(np.array([0.02, 0.2]), 0.2) is None
    idx, value, limit = pose_lost(np.array([0.02, 0.21]), 0.2)
    assert list(idx) == [1] and value == 0.21 and limit == 0.2


def test_separation_fires_just_under_the_limit_and_names_the_pair():
    assert too_close(points([0, 0, 1], [0.151, 0, 1], [1, 1, 1]), 0.15) is None
    idx, value, limit = too_close(points([0, 0, 1], [0.149, 0, 1], [1, 1, 1]), 0.15)
    assert list(idx) == [0, 1] and value == pytest.approx(0.149) and limit == 0.15


def test_separation_is_quiet_for_one_drone():
    assert too_close(points([0, 0, 1]), 0.15) is None


def test_tracking_fires_past_the_limit_and_ignores_drones_without_a_setpoint():
    measured = points([0, 0, 1], [1, 0, 1], [2, 0, 1])
    setpoints = points([0.29, 0, 1], [1, 0.31, 1], [np.nan] * 3)
    idx, value, limit = tracking_error(measured, setpoints, 0.30)
    assert list(idx) == [1] and value == pytest.approx(0.31) and limit == 0.30
    assert tracking_error(measured[:1], setpoints[:1], 0.30) is None


def test_tilt_fires_past_the_limit():
    def about_x(angle):  # quaternion x, y, z, w of a rotation about x
        return [np.sin(angle / 2), 0.0, 0.0, np.cos(angle / 2)]

    quats = np.array([about_x(0.0), about_x(0.69), about_x(0.71)])
    idx, value, limit = tilt(quats, 0.70)
    assert list(idx) == [2] and value == pytest.approx(0.71) and limit == 0.70
