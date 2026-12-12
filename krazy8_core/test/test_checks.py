import numpy as np

from krazy8_core.checks import check_plan
from krazy8_core.geometry import window_from_pose
from krazy8_core.plan import Plan

W = window_from_pose([0, 0, 1], [0, 0, 0, 1], "x", 0.9)  # wall at x = 0, window centred at height 1


def tiny_plan(points, label="cross", dt=0.1):
    """A plan of drones standing still at `points` (N, 3) for 3 samples."""
    pos = np.repeat(np.asarray(points, float)[:, None, :], 3, axis=1)
    return Plan(np.arange(3) * dt, pos, np.zeros_like(pos), np.zeros_like(pos), np.full(3, label))


def rules(plan, params):
    return {v.rule for v in check_plan(plan, W, params)}


def test_good_plan_passes(params):
    assert rules(tiny_plan([[-1, 0, 1], [-1, 0.5, 1]]), params) == set()


def test_room(params):
    assert rules(tiny_plan([[-2.1, 0, 1]]), params) == {"room"}


def test_room_margin(params):
    """A position inside the room but closer to a wall than room_margin is a violation."""
    inside = params.room_max[0] - params.room_margin
    assert rules(tiny_plan([[inside - 0.01, 0, 1]]), params) == set()
    assert rules(tiny_plan([[inside + 0.01, 0, 1]]), params) == {"room"}
    assert rules(tiny_plan([[-1, params.room_min[1] + params.room_margin - 0.01, 1]]), params) == {"room"}


def test_min_height(params):
    assert rules(tiny_plan([[-1, 0, 0.45]]), params) == {"min_height"}


def test_wall_slab_outside_the_window(params):
    assert rules(tiny_plan([[0.0, 0.8, 1.0]]), params) == {"wall"}
    assert rules(tiny_plan([[0.0, 0.0, 1.0]]), params) == set()  # on the window axis


def test_separation(params):
    assert "separation" in rules(tiny_plan([[-1, 0, 1], [-1, 0.14, 1]]), params)


def test_formation_band_only_in_formation_and_hold(params):
    pts = [[-1, 0, 1], [-1, 0.40, 1]]
    assert rules(tiny_plan(pts, "formation"), params) == {"formation_band"}
    assert rules(tiny_plan(pts, "hold"), params) == {"formation_band"}
    assert rules(tiny_plan(pts, "cross"), params) == set()


def test_downwash(params):
    assert rules(tiny_plan([[-1, 0, 1.0], [-1, 0.1, 0.7]]), params) == {"downwash"}
    assert rules(tiny_plan([[-1, 0, 1.0], [-1, 0.3, 0.7]]), params) == set()


def test_speed_and_accel(params):
    plan = tiny_plan([[-1, 0, 1]])
    plan.vel[0, 1] = [params.max_speed + 1, 0, 0]
    plan.acc[0, 2] = [0, params.max_accel + 1, 0]
    found = check_plan(plan, W, params)
    assert {v.rule for v in found} == {"speed", "accel"}
    assert next(v for v in found if v.rule == "speed").t == plan.t[1]
