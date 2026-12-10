from krazy8_control.mission_node import level_drones


def test_a_level_flies_the_first_drones():
    names = ["cf1", "cf2", "cf3"]
    assert [level_drones(names, n) for n in (1, 2, 3)] == [["cf1"], ["cf1", "cf2"], names]
