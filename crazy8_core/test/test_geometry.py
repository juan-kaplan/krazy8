import numpy as np
import pytest

from crazy8_core.geometry import radial_distance, side, signed_distance, window_from_pose

S = np.sqrt(0.5)


def test_identity_pose_normal_is_the_named_axis():
    for axis, expected in (("x", [1, 0, 0]), ("y", [0, 1, 0]), ("z", [0, 0, 1])):
        w = window_from_pose([0, 0, 1], [0, 0, 0, 1], axis, 0.0)
        assert np.allclose(w.normal, expected)


def test_yaw_90_turns_x_into_y():
    w = window_from_pose([0, 0, 1], [0, 0, S, S], "x", 0.9)
    assert np.allclose(w.normal, [0, 1, 0])


def test_distances_and_side():
    w = window_from_pose([1, 0, 1], [0, 0, 0, 1], "x", 0.9)
    pts = np.array([[3.0, 0.0, 1.0], [0.0, 3.0, 5.0]])
    assert np.allclose(signed_distance(pts, w), [2, -1])
    assert np.allclose(radial_distance(pts, w), [0, 5])
    assert list(side(pts, w)) == [1, -1]


def test_vertical_normal_is_rejected():
    with pytest.raises(ValueError, match="horizontal"):
        window_from_pose([0, 0, 1], [0, 0, 0, 1], "z", 0.9)
