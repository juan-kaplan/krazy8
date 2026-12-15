"""The assignment's rules, computed on what the drones actually flew (measured poses). No ROS here.

A `Level` is the record of one level of the mission; `check_level` gives one `Result` per rule. The rules never use
krazy8_core.checks (the planner's own checks): a bug there must not hide itself in the verdict. Verdicts: PASS, FAIL,
N/A (the rule does not apply, e.g. formation with one drone). A rule that needs data the run lacks (home, window, goal)
FAILS: a missing input is never a pass.
"""

import csv
from dataclasses import dataclass, field
from itertools import combinations

import numpy as np
from krazy8_core.geometry import radial_distance, side, signed_distance

FLYING = ("TAKEOFF", "REPLAN", "STREAM", "OUTBOUND", "HOLD", "RETURN", "LAND")  # mission states with drones in the air
CRUISE = ("REPLAN", "STREAM", "OUTBOUND", "HOLD", "RETURN")  # flying, outside takeoff and landing
FORMATION_LABELS = ("formation", "hold")  # the plan's labels while the shape is settled (the planner's own)


@dataclass(frozen=True)
class Limits:
    """Every value of checker.yaml (no defaults: the yaml is the one place they live)."""

    room_min: np.ndarray
    room_max: np.ndarray
    room_tolerance: float
    min_height: float
    min_height_tolerance: float
    wall_thickness: float
    window_radius: float
    wall_clearance: float
    window_normal_axis: str
    min_normal_horizontal: float
    drone_radius: float
    min_separation: float
    formation_min: float
    formation_max: float
    formation_grace: float
    downwash_radius: float
    downwash_dz: float
    hold_time: float
    hold_tolerance: float
    way_back_height: float
    way_back_tolerance: float
    landing_xy_tolerance: float
    landing_z_tolerance: float
    pose_timeout: float


@dataclass
class Level:
    level: int
    names: list
    ts: list = field(default_factory=list)  # sample times (s): one per pose message while the drones fly
    rows: list = field(default_factory=list)  # (N, 3) positions of the level's drones, nan for a drone missing
    states: list = field(default_factory=list)  # mission state at each sample
    labels: list = field(default_factory=list)  # plan label at each sample ("" unknown)
    window: object = None  # krazy8_core.geometry.Window at the level's PLANNING
    goal: object = None  # (3,)
    homes: object = None  # (N, 3) each drone's ORIGEN
    back: object = None  # (N, 3) poses when RETURN ended
    final: object = None  # (N, 3) poses when the landing ended
    t_start: float = 0.0  # takeoff began
    t_end: float = 0.0  # landing ended (or the level was cut)
    end: str = ""  # BETWEEN, DONE, ABORTED, or "" if the run stopped
    aborted_in: str = ""  # the state the mission was in when it aborted
    events: list = field(default_factory=list)  # safety events (text)
    emergencies: list = field(default_factory=list)  # drones the commander reported in EMERGENCY


@dataclass
class Result:
    rule: str
    verdict: str
    value: float = np.nan  # the worst value measured
    limit: float = np.nan
    t: float = np.nan  # when
    who: str = ""
    note: str = ""


def judge(rule, margin, value, limit, times, who, note=""):
    """Worst entry of `margin` (M, K; >= 0 passes, inf or nan: not applicable); value and limit have its shape."""
    margin = np.where(np.isnan(margin), np.inf, margin)
    if not np.isfinite(margin).any():
        return Result(rule, "N/A", note=note)
    i, k = np.unravel_index(np.argmin(margin), margin.shape)
    return Result(
        rule,
        "PASS" if margin[i, k] >= 0 else "FAIL",
        float(np.broadcast_to(value, margin.shape)[i, k]),
        float(np.broadcast_to(limit, margin.shape)[i, k]),
        float(times[i]),
        who[k],
        note,
    )


def fail(rule, note):
    return Result(rule, "FAIL", note=note)


def settled(label, t, grace):
    """Samples in a formation label, `grace` s after the run of such labels began and until `grace` s before it ended."""
    inside, out, i = np.isin(label, FORMATION_LABELS), np.zeros(len(t), bool), 0
    while i < len(t):
        if not inside[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(t) and inside[j + 1]:
            j += 1
        out[i : j + 1] = (t[i : j + 1] >= t[i] + grace) & (t[i : j + 1] <= t[j] - grace)
        i = j + 1
    return out


def longest_run(ok, t):
    """(duration, start time) of the longest run of True samples."""
    best, i = (0.0, np.nan), 0
    while i < len(ok):
        if ok[i]:
            j = i
            while j + 1 < len(ok) and ok[j + 1]:
                j += 1
            best = max(best, (float(t[j] - t[i]), float(t[i])), key=lambda b: b[0])
            i = j + 1
        else:
            i += 1
    return best


def check_level(L, p) -> list:
    """Every rule on one level."""
    t, pos = np.asarray(L.ts, float), np.asarray(L.rows, float).reshape(len(L.ts), len(L.names), 3)
    state, label = np.asarray(L.states, dtype=object), np.asarray(L.labels, dtype=object)
    names, n = list(L.names), len(L.names)
    pairs = list(combinations(range(n), 2))
    pair_names = [f"{names[i]}-{names[j]}" for i, j in pairs]
    diff = np.stack([pos[:, i] - pos[:, j] for i, j in pairs], axis=1) if pairs else np.zeros((len(t), 0, 3))
    dist = np.linalg.norm(diff, axis=2)
    out = []

    # 1. room
    inside = np.minimum(pos - (p.room_min - p.room_tolerance), (p.room_max + p.room_tolerance) - pos).min(axis=2)
    out.append(judge("room", inside, inside, 0.0, t, names))  # value: m inside the room box (negative: outside)
    # 2. minimum height, flying outside takeoff and landing
    cruise = np.isin(state, CRUISE)[:, None]
    out.append(
        judge(
            "min_height",
            np.where(cruise, pos[:, :, 2] - (p.min_height - p.min_height_tolerance), np.inf),
            pos[:, :, 2],
            p.min_height,
            t,
            names,
        )
    )
    # 3. the wall: inside the wall's slab (half thickness + D_P) a drone must be within the opening
    if L.window is None or L.goal is None or L.homes is None:
        out.append(fail("wall", "no window, goal or home"))
    else:
        slab, opening = p.wall_thickness / 2 + p.wall_clearance, p.window_radius - p.drone_radius
        radial = radial_distance(pos, L.window)
        res = judge(
            "wall",
            np.where(np.abs(signed_distance(pos, L.window)) < slab, opening - radial, np.inf),
            radial,
            opening,
            t,
            names,
        )
        if res.verdict == "N/A":
            same = side(np.mean(L.homes, axis=0), L.window) == side(np.asarray(L.goal), L.window)
            res = Result("wall", "PASS", note="no crossing needed") if same else fail("wall", "never crossed the wall")
        out.append(res)
    # 4. separation, always
    out.append(
        judge(
            "separation", dist - p.min_separation, dist, p.min_separation, t, pair_names, "one drone" if n == 1 else ""
        )
    )
    # 5. formation: only while the plan's shape is settled (not takeoff, landing or the window crossing)
    band = np.minimum(dist - p.formation_min, p.formation_max - dist)
    on = settled(label, t, p.formation_grace)[:, None]
    out.append(
        judge(
            "formation",
            np.where(on, band, np.inf),
            dist,
            np.where(dist - p.formation_min < p.formation_max - dist, p.formation_min, p.formation_max),
            t,
            pair_names,
            "one drone" if n == 1 else "",
        )
    )
    # 6. no drone directly below another (downwash)
    dz, horizontal = np.abs(diff[:, :, 2]), np.linalg.norm(diff[:, :, :2], axis=2)
    out.append(
        judge(
            "downwash",
            np.where(dz > p.downwash_dz, horizontal - p.downwash_radius, np.inf),
            horizontal,
            p.downwash_radius,
            t,
            pair_names,
            "one drone" if n == 1 else "",
        )
    )
    # 7. hold: the group centre within hold_tolerance of the goal for hold_time
    if L.goal is None:
        out.append(fail("hold", "no goal"))
    else:
        long, start = longest_run(np.linalg.norm(pos.mean(axis=1) - L.goal, axis=1) <= p.hold_tolerance, t)
        out.append(
            Result(
                "hold",
                "PASS" if long >= p.hold_time else "FAIL",
                long,
                p.hold_time,
                start,
                "group",
                f"longest stay within {p.hold_tolerance} m of the goal",
            )
        )
    # 8. the way back (0.50 m above ORIGEN when RETURN ends) and the landing on ORIGEN
    if L.homes is None:
        out += [fail("way_back", "no home"), fail("landing", "no home")]
    else:
        homes = np.asarray(L.homes, float)
        out.append(
            fail("way_back", "RETURN never ended")
            if L.back is None
            else judge(
                "way_back",
                p.way_back_tolerance
                - (d := np.linalg.norm(np.asarray(L.back) - (homes + [0, 0, p.way_back_height]), axis=1))[None],
                d[None],
                p.way_back_tolerance,
                [L.t_end],
                names,
                f"distance to the point {p.way_back_height} m above ORIGEN",
            )
        )
        if L.final is None:
            out.append(fail("landing", "landing never ended"))
        else:
            e = np.asarray(L.final) - homes
            xy, z = np.linalg.norm(e[:, :2], axis=1), e[:, 2]
            out.append(
                judge(
                    "landing",
                    np.concatenate([p.landing_xy_tolerance - xy, p.landing_z_tolerance - z])[None],
                    np.concatenate([xy, z])[None],
                    np.r_[np.full(n, p.landing_xy_tolerance), np.full(n, p.landing_z_tolerance)][None],
                    [L.t_end],
                    [f"{m} xy" for m in names] + [f"{m} z" for m in names],
                )
            )
    # 9. no pose gap while flying, no safety event, no drone in EMERGENCY
    gaps = []
    for i in range(n):
        seen = t[~np.isnan(pos[:, i, 0])]
        times = np.r_[L.t_start, seen, max(L.t_end, L.t_start)]
        g = np.diff(times)
        gaps.append((g.max(), times[g.argmax()]))
    if len(t) == 0:
        out.append(fail("pose_gap", "no poses while flying"))
    else:
        k = int(np.argmax([g for g, _ in gaps]))
        out.append(
            Result(
                "pose_gap",
                "PASS" if gaps[k][0] <= p.pose_timeout else "FAIL",
                gaps[k][0],
                p.pose_timeout,
                gaps[k][1],
                names[k],
            )
        )
    out.append(
        Result("safety_event", "FAIL" if L.events else "PASS", float(len(L.events)), 0.0, note="; ".join(L.events))
    )
    out.append(
        Result(
            "emergency",
            "FAIL" if L.emergencies else "PASS",
            float(len(L.emergencies)),
            0.0,
            who=" ".join(L.emergencies),
        )
    )
    # 10. the level reached its end
    reached = L.end in ("BETWEEN", "DONE")
    out.append(
        Result(
            "completed",
            "PASS" if reached else "FAIL",
            note=L.end if reached else (f"ABORTED in {L.aborted_in}" if L.end == "ABORTED" else "run not finished"),
        )
    )
    return out


def format_table(levels, results) -> str:
    """The terminal table: a block per level."""
    lines = []
    num = lambda x: "-" if np.isnan(x) else f"{x:.3f}"  # noqa: E731
    for L, rs in zip(levels, results):
        lines += [
            "",
            f"Level {L.level} ({', '.join(L.names)}): {'PASS' if all(r.verdict != 'FAIL' for r in rs) else 'FAIL'}",
            f"  {'rule':<13}{'verdict':<8}{'worst':>9}{'limit':>9}{'at t (s)':>10}  drones / note",
        ]
        lines += [
            f"  {r.rule:<13}{r.verdict:<8}{num(r.value):>9}{num(r.limit):>9}{num(r.t):>10}  "
            f"{(r.who + '  ' + r.note).strip()}"
            for r in rs
        ]
    return "\n".join(lines)


def write_csv(path, levels, results):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["level", "rule", "verdict", "worst_value", "limit", "time_of_worst", "drones", "note"])
        for L, rs in zip(levels, results):
            w.writerows([L.level, r.rule, r.verdict, r.value, r.limit, r.t, r.who, r.note] for r in rs)
