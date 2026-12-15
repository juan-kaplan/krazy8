"""Every rule of the checker on synthetic tracks: the good run passes, and one change makes exactly that rule fail."""

from pathlib import Path

import numpy as np
import pytest
import yaml
from krazy8_core.geometry import Window
from krazy8_sim.requirements import Level, Limits, check_level, longest_run, settled

CONFIG = Path(__file__).resolve().parents[2] / "krazy8_bringup" / "config"


def limits():
    values = yaml.safe_load((CONFIG / "checker.yaml").read_text())["requirements_checker"]["ros__parameters"]
    values = {k: v for k, v in values.items() if k in Limits.__dataclass_fields__}
    return Limits(**dict(values, room_min=np.array(values["room_min"]), room_max=np.array(values["room_max"])))


P = limits()
T = np.arange(0, 6.0, 0.02)
HOME = np.array([[-1.5, -0.1375, 0.06], [-1.5, 0.1375, 0.06]])
HOVER = HOME + [0, 0, 0.52]


def good():
    """Two drones hovering 0.275 m apart in formation on the -x side (the goal is there too, so no crossing)."""
    L = Level(
        2,
        ["cf1", "cf2"],
        ts=list(T),
        rows=[HOVER.copy() for _ in T],
        states=["HOLD"] * len(T),
        labels=["hold"] * len(T),
    )
    L.window, L.goal, L.homes = (
        Window(np.array([0.0, 0.0, 1.0]), np.array([1.0, 0, 0])),
        HOVER.mean(axis=0),
        HOME.copy(),
    )
    L.back, L.final, L.end, L.t_end = HOVER.copy(), HOME + [0, 0.01, 0.0], "BETWEEN", T[-1]
    return L


def verdicts(L):
    return {r.rule: r for r in check_level(L, P)}


def edit(mutate):
    L = good()
    rows = np.array(L.rows)
    mutate(L, rows)
    L.rows = list(rows)
    return L


def only_fails(L, rule):
    v = verdicts(L)
    assert v[rule].verdict == "FAIL", v[rule]
    assert [k for k, r in v.items() if r.verdict == "FAIL"] == [rule], {k: r.verdict for k, r in v.items()}
    return v[rule]


def test_a_good_run_passes_and_no_crossing_is_not_a_failure():
    v = verdicts(good())
    assert all(r.verdict in ("PASS", "N/A") for r in v.values()), v
    assert v["wall"].note == "no crossing needed"
    assert v["hold"].value >= P.hold_time


def test_room():
    def out(L, rows):
        rows[100:110, 0, 0] = 2.3
        L.goal = None

    r = verdicts(edit(out))["room"]
    assert r.verdict == "FAIL" and r.value == pytest.approx(-0.3) and r.who == "cf1"


def test_too_low_while_flying_but_not_in_takeoff_or_landing():
    def low(L, rows):
        rows[50, 1, 2] = 0.40

    r = verdicts(edit(low))["min_height"]
    assert r.verdict == "FAIL" and r.value == 0.40 and r.who == "cf2"

    def landing(L, rows):
        rows[50, 1, 2] = 0.40
        L.states[50] = "LAND"

    assert verdicts(edit(landing))["min_height"].verdict == "PASS"


def test_through_the_wall_outside_the_window():
    def through(L, rows):
        rows[:, :, 0] = 0.0  # sitting in the wall...
        rows[:, 0, 1] = 1.0  # ...1 m from the window axis (opening is 0.23)
        rows[:, 1, 1] = 1.3
        L.goal = np.array([0, 1.15, 1.0])

    r = verdicts(edit(through))["wall"]
    assert r.verdict == "FAIL" and r.value > P.window_radius - P.drone_radius


def test_crossing_through_the_window_passes_and_missing_the_crossing_fails():
    def cross(L, rows):
        rows[:, :, 0] = np.linspace(-1.5, 1.5, len(T))[:, None]  # along the window axis (y = 0.1375: inside)
        rows[:, :, 1] = [0.0, 0.1]
        rows[:, :, 2] = 1.0  # the window centre's height
        L.goal = np.array([1.5, 0, 1.0])

    assert verdicts(edit(cross))["wall"].verdict == "PASS"

    def never(L, rows):
        L.goal = np.array([1.5, 0, 1.0])  # goal on the other side, drones never go

    assert verdicts(edit(never))["wall"].verdict == "FAIL"


def test_two_too_close():
    def close(L, rows):
        rows[200:210, 1, 1] = rows[200:210, 0, 1] + 0.10

    r = verdicts(edit(close))["separation"]
    assert r.verdict == "FAIL" and r.value == pytest.approx(0.10) and r.who == "cf1-cf2"


def test_formation_out_of_band_only_while_settled():
    def wide(L, rows):
        rows[:, 1, 1] = rows[:, 0, 1] + 0.40

    r = verdicts(edit(wide))["formation"]
    assert r.verdict == "FAIL" and r.limit == P.formation_max

    def wide_but_crossing(L, rows):
        rows[:, 1, 1] = rows[:, 0, 1] + 0.40
        L.labels = ["cross"] * len(T)

    assert verdicts(edit(wide_but_crossing))["formation"].verdict == "N/A"


def test_the_grace_at_the_ends_of_a_formation_run():
    t = np.arange(0, 3, 0.1)
    on = settled(np.array(["formation"] * len(t), dtype=object), t, 0.5)
    assert not on[0] and on[5] and on[-6] and not on[-1]


def test_one_below_another():
    def below(L, rows):
        rows[:, 1, :2] = rows[:, 0, :2] + 0.05
        rows[:, 1, 2] = rows[:, 0, 2] - 0.30

    r = verdicts(edit(below))["downwash"]
    assert r.verdict == "FAIL" and r.value == pytest.approx(0.0707, abs=1e-3)


def test_hold_too_short():
    def short(L, rows):
        rows[:, :, 2] += np.where(np.arange(len(T)) % 90 < 45, 0.0, 0.5)[:, None]  # leaves the goal every 0.9 s

    r = verdicts(edit(short))["hold"]
    assert r.verdict == "FAIL" and r.value < P.hold_time


def test_longest_run():
    assert longest_run(np.array([1, 1, 0, 1, 1, 1], bool), np.arange(6.0)) == (2.0, 3.0)


def test_landing_off_origen_and_way_back_off_origen():
    L = good()
    L.final = HOME + [0.3, 0, 0]
    r = only_fails(L, "landing")
    assert r.value == pytest.approx(0.3)
    L = good()
    L.back = HOVER + [0, 0, 0.3]
    assert only_fails(L, "way_back").value == pytest.approx(0.32, abs=1e-6)


def test_a_pose_gap():
    L = good()
    keep = [i for i in range(len(T)) if not 100 <= i < 125]  # 0.5 s without any pose
    L.ts, L.rows = [L.ts[i] for i in keep], [L.rows[i] for i in keep]
    L.states, L.labels = [L.states[i] for i in keep], [L.labels[i] for i in keep]
    r = only_fails(L, "pose_gap")
    assert r.value == pytest.approx(0.52, abs=1e-6)


def test_a_safety_event_an_emergency_and_an_abort():
    L = good()
    L.events = ["wall: cf1 hit the wall"]
    assert only_fails(L, "safety_event").note.startswith("wall")
    L = good()
    L.emergencies = ["cf2"]
    assert only_fails(L, "emergency").who == "cf2"
    L = good()
    L.end, L.aborted_in, L.final = "ABORTED", "OUTBOUND", None
    v = verdicts(L)
    assert v["completed"].note == "ABORTED in OUTBOUND" and v["completed"].verdict == "FAIL"


def test_missing_inputs_fail_instead_of_passing():
    L = good()
    L.homes = None
    v = verdicts(L)
    assert v["way_back"].verdict == "FAIL" and v["landing"].verdict == "FAIL"


def test_checker_yaml_agrees_with_planner_yaml():
    mine = yaml.safe_load((CONFIG / "checker.yaml").read_text())["requirements_checker"]["ros__parameters"]
    planner = yaml.safe_load((CONFIG / "planner.yaml").read_text())["planner_node"]["ros__parameters"]
    for key in (
        "room_min",
        "room_max",
        "min_height",
        "wall_thickness",
        "window_radius",
        "wall_clearance",
        "window_normal_axis",
        "min_normal_horizontal",
        "drone_radius",
        "min_separation",
        "formation_min",
        "formation_max",
        "downwash_radius",
        "downwash_dz",
        "hold_time",
    ):
        assert mine[key] == planner[key], key
