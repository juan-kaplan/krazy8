from krazy8_control.hold import held, held_since


def test_held_since_keeps_the_first_time_and_resets_when_false():
    since = held_since(None, True, 1.0)
    assert since == 1.0
    assert held_since(since, True, 2.5) == 1.0
    assert held_since(since, False, 3.0) is None
    assert held_since(None, True, 4.0) == 4.0


def test_held_needs_the_whole_duration():
    assert not held(None, 10.0, 1.0)
    assert not held(5.0, 5.9, 1.0)
    assert held(5.0, 6.0, 1.0)
