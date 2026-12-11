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


def test_tilt_debounce_ignores_the_labs_mocap_glitch_but_not_a_real_tilt():
    """The 4 Dec bag: tilt samples (deg) every 8 ms, 161-164 degrees alternating with 8-15 degrees."""
    glitch = [161.4, 15.5, 162.9, 10.0, 162.2, 9.5, 164.2, 8.4, 4.4]
    since, fired = None, False
    for k, tilt in enumerate(glitch * 3):
        since = held_since(since, tilt > 40.0, k * 0.008)
        fired = fired or held(since, k * 0.008, 0.1)
    assert not fired
    since = None
    for k in range(20):  # a drone really over 40 degrees for 0.16 s
        since = held_since(since, True, k * 0.008)
    assert held(since, 19 * 0.008, 0.1)
