from krazy8_sim.scenario_node import level_window

CENTERS = [0.0, 0.0, 1.0,  0.0, 0.4, 1.2]
QUATS = [0.0, 0.0, 0.0, 1.0,  0.0, 0.0, 0.1, 0.9]


def test_each_level_has_its_window():
    assert level_window(CENTERS, QUATS, 1) == ([0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0])
    assert level_window(CENTERS, QUATS, 2) == ([0.0, 0.4, 1.2], [0.0, 0.0, 0.1, 0.9])


def test_a_level_past_the_last_window_uses_the_last():
    assert level_window(CENTERS, QUATS, 3) == level_window(CENTERS, QUATS, 2)
