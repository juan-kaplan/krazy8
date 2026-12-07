import numpy as np
import pytest

from krazy8_core.formation import line_offsets, slots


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
