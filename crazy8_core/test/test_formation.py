import numpy as np
import pytest

from crazy8_core.formation import blend, line_offsets, slots


@pytest.mark.parametrize("n", [1, 2, 3])
def test_slots_are_in_the_band_centred_and_level(params, n):
    s = slots(n, params)
    assert np.allclose(s.mean(axis=0), 0) and np.all(s[:, 2] == 0)
    for i in range(n):
        for j in range(i + 1, n):
            assert np.isclose(np.linalg.norm(s[i] - s[j]), params.formation_side)


def test_four_drones_are_not_a_formation(params):
    with pytest.raises(ValueError):
        slots(4, params)


def test_line_has_the_lead_first_and_the_spacing(params):
    tri = np.array([[0.2, 0, 0], [-0.1, 0.1, 0], [-0.1, -0.1, 0]])
    d = np.array([1.0, 0, 0])
    line = line_offsets(tri, d, params)
    assert line[0, 0] == params.line_spacing
    assert np.allclose(sorted(line[:, 0]), [-params.line_spacing, 0, params.line_spacing])
    assert np.all(line[:, 1:] == 0)


def test_blend_is_continuous_and_reaches_the_ends(params):
    length = 2.0
    x = np.linspace(0, length, 20001)
    for mode, first, last in (("in", 0, 1), ("out", 1, 0)):
        w = blend(x, length, mode, params)
        assert w[0] == first and np.isclose(w[-1], last)
        assert np.abs(np.diff(w)).max() < 0.01  # no jump
    assert np.all(blend(x, length, None, params) == 0) and np.all(blend(x, length, "cross", params) == 1)


def test_blend_on_a_leg_shorter_than_break_radius_uses_the_whole_leg(params):
    x = np.linspace(0, 0.2, 11)
    w = blend(x, 0.2, "in", params)
    assert w[0] == 0 and np.isclose(w[-1], 1)
