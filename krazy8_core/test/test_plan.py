from dataclasses import replace

import numpy as np
import pytest

from krazy8_core.checks import check_plan
from krazy8_core.geometry import window_from_pose
from krazy8_core.plan import make_plan

SAME_SIDE_GOAL = [-0.9, 0.5, 1.0]


def build(mission, params, n, goal=None):
    window, origins, g = mission
    origins = origins[:n]
    starts = origins + [0, 0, params.takeoff_height]
    return make_plan(starts, origins, g if goal is None else goal, window, params), starts, origins


@pytest.mark.parametrize("goal", [None, SAME_SIDE_GOAL], ids=["cross", "same_side"])
@pytest.mark.parametrize("n", [1, 2, 3])
def test_example_plan_passes_every_check(mission, params, n, goal):
    plan, _, _ = build(mission, params, n, goal)
    assert check_plan(plan, mission[0], params) == []


@pytest.mark.parametrize("n", [1, 2, 3])
def test_plan_starts_at_starts_and_ends_above_origins(mission, params, n):
    plan, starts, origins = build(mission, params, n)
    assert np.array_equal(plan.pos[:, 0], starts)
    assert np.allclose(plan.pos[:, -1], origins + [0, 0, params.takeoff_height], atol=1e-12)
    assert np.allclose(plan.vel[:, 0], 0, atol=1e-2) and np.allclose(plan.vel[:, -1], 0, atol=1e-2)


def test_labels_follow_the_legs(mission, params):
    plan, _, _ = build(mission, params, 3)
    order = [plan.label[0]] + [b for a, b in zip(plan.label, plan.label[1:]) if a != b]
    assert order == [
        "assemble",
        "formation",
        "morph",
        "cross",
        "morph",
        "formation",
        "hold",
        "formation",
        "morph",
        "cross",
        "morph",
        "formation",
        "disassemble",
    ]


def test_same_side_plan_never_crosses_the_wall(mission, params):
    plan, _, _ = build(mission, params, 3, SAME_SIDE_GOAL)
    assert "cross" not in plan.label and np.all(plan.pos[..., 0] < 0)


def test_hold_lasts_hold_time_at_goal_plus_slots(mission, params):
    plan, _, _ = build(mission, params, 3)
    hold = plan.pos[:, plan.label == "hold"]
    assert np.isclose(hold.shape[1] * params.plan_dt, params.hold_time, atol=params.plan_dt)
    assert np.allclose(hold, hold[:, :1])
    assert np.allclose(hold.mean(axis=0), mission[2])


def test_positions_never_jump(mission, params):
    plan, _, _ = build(mission, params, 3)
    assert np.abs(np.diff(plan.pos, axis=1)).max() < params.max_speed * params.plan_dt


def test_rotated_window_is_crossed_along_its_normal(mission, params):
    s = np.sqrt(0.5)
    window = window_from_pose([0, 0, 1], [0, 0, s, s], "x", 0.9)  # wall normal is world y
    origins = np.array([[0.0, -1.2, 0.0], [0.4, -1.2, 0.0]])
    plan = make_plan(origins + [0, 0, 0.5], origins, [0.2, 1.2, 1.0], window, params)
    assert check_plan(plan, window, params) == []
    crossing = plan.pos[:, plan.label == "cross"]
    assert np.allclose(crossing[..., 0], 0)  # the wall normal is y, so x stays on the window axis


@pytest.mark.parametrize("approach", [0.0, 0.1, 0.3, 1.0])
@pytest.mark.parametrize("window_radius", [0.30, 0.12])
def test_plan_is_valid_for_any_approach_distance_and_window_size(mission, params, approach, window_radius):
    p = replace(params, approach_distance=approach, window_radius=window_radius)
    plan, _, _ = build(mission, p, 3)
    assert check_plan(plan, mission[0], p) == []


@pytest.mark.parametrize("n", [2, 3])
def test_no_drone_moves_backwards_to_join_the_line(mission, params, n):
    plan, _, _ = build(mission, params, n)
    window = mission[0]
    inbound = np.nonzero(plan.label == "cross")[0][0]
    morph = (plan.label == "morph") & (np.arange(len(plan.t)) < inbound)
    along = (
        plan.vel[:, morph] @ -window.normal * np.sign(plan.pos[0, 0] @ window.normal - window.center @ window.normal)
    )
    assert along.min() > -1e-3


def test_plan_is_smooth_and_only_stops_at_the_hold(mission, params):
    plan, _, _ = build(mission, params, 3)
    speed = np.linalg.norm(plan.vel, axis=2).max(axis=0)
    hold = np.nonzero(plan.label == "hold")[0]
    settled = 0.5 / params.plan_dt  # samples to leave the start and approach the hold
    between = speed[int(settled) : hold[0] - int(settled)]
    assert between.min() > 0.05  # never at rest between assemble and the hold
    assert np.abs(np.diff(plan.acc, axis=1)).max() < params.max_accel * 0.2  # no jumps in acceleration


def test_assemble_slowdown_makes_the_first_leg_gentler(mission, params):
    peak = lambda prm: np.linalg.norm(build(mission, prm, 3)[0].acc[:, :40], axis=2).max()  # the first 0.8 s
    assert peak(replace(params, assemble_slowdown=1.5)) < 0.7 * peak(replace(params, assemble_slowdown=1.0))


def test_goal_too_close_to_a_wall_for_the_formation_is_refused(mission, params):
    """room_margin: the group centre stays on the goal, so the plan fails where the formation does not fit."""
    goal = [params.room_max[0] - params.room_margin - 0.05, 0.0, 1.0]  # 0.05 m inside the margin box
    ok = {}
    for n in (1, 2, 3):
        plan, _, _ = build(mission, params, n, goal)
        ok[n] = {v.rule for v in check_plan(plan, mission[0], params)}
    assert ok[1] == set() and ok[3] == {"room"}  # a single drone sits on the centre, a triangle reaches 0.14 m further


def test_arrival_slowdown_brakes_gently_and_costs_little_time(mission, params):
    slow, fast = (build(mission, replace(params, arrival_slowdown=s), 3)[0] for s in (params.arrival_slowdown, 1.0))
    hold = lambda plan: np.flatnonzero(plan.label == "hold")[0]  # noqa: E731
    brake = lambda plan: np.linalg.norm(plan.acc[:, hold(plan) - 100 : hold(plan)], axis=2).max()  # noqa: E731  last 2 s
    assert brake(slow) < 0.7 * brake(fast)
    assert slow.t[hold(slow)] < 1.2 * fast.t[hold(fast)]
