"""Every value of the assignment and every tuning value, in one dataclass.

Lengths in metres, times in seconds, angles in radians, frame: world (Motive), z up.
There are no defaults here: config/example.yaml is the one place the values live.
"""

from dataclasses import dataclass, fields

import numpy as np


@dataclass(frozen=True)
class Params:
    room_min: np.ndarray        # x, y, z lower bounds
    room_max: np.ndarray
    room_margin: float          # every planned position stays at least this far inside the room box (the drones overshoot the plan)
    min_height: float           # minimum flight height
    takeoff_height: float       # hover height above the origin after our takeoff
    wall_thickness: float       # dP
    window_radius: float        # r_v
    wall_clearance: float       # D_P, kept from the wall plane
    window_normal_axis: str     # 'x', 'y' or 'z': column of the window rotation that is the wall normal
    min_normal_horizontal: float  # a wall whose normal has a smaller horizontal part is rejected
    drone_radius: float
    min_separation: float       # emergency distance between two drones
    formation_side: float       # distance between neighbours in the formation
    formation_min: float
    formation_max: float
    formation_yaw: float        # turns the formation about z
    line_spacing: float         # distance between neighbours in the line through the window
    approach_distance: float    # the group centre's distance to the wall plane when the line is formed
    break_radius: float         # minimum length of the run along the window axis where the line forms or dissolves
    downwash_radius: float      # horizontal distance under which one drone must not be below another
    downwash_dz: float          # ... if it is more than this lower
    leg_overlap: float          # the next leg starts this fraction of the shorter leg's time before the current one ends (0: stop)
    seconds_per_metre: float    # speed limit, through leg durations
    max_accel: float
    assemble_slowdown: float    # the assemble and disassemble legs take this many times longer than their duration rule (>= 1)
    morph_slowdown: float       # the morph legs (line <-> formation) take this many times longer than their duration rule (>= 1)
    arrival_slowdown: float     # the last leg into the goal takes this many times longer than its duration rule (>= 1)
    max_speed: float
    hold_time: float
    plan_dt: float              # sample period of the plan
    tol: float                  # slack for float noise in the checks

    @classmethod
    def from_dict(cls, d: dict) -> "Params":
        names = {f.name for f in fields(cls)}
        if names - d.keys():
            raise ValueError(f"missing parameters: {sorted(names - d.keys())}")
        if d.keys() - names:
            raise ValueError(f"unknown parameters: {sorted(d.keys() - names)}")
        d = dict(d, room_min=np.asarray(d["room_min"], float), room_max=np.asarray(d["room_max"], float))
        p = cls(**d)
        if np.any(p.room_min >= p.room_max):
            raise ValueError("room_min must be below room_max")
        if p.window_normal_axis not in ("x", "y", "z"):
            raise ValueError("window_normal_axis must be 'x', 'y' or 'z'")
        if p.room_margin < 0 or np.any(2 * p.room_margin >= p.room_max - p.room_min):
            raise ValueError("room_margin must be at least 0 and leave room inside the box")
        if not p.formation_min <= p.formation_side <= p.formation_max:
            raise ValueError("formation_side must lie in [formation_min, formation_max]")
        if not 0 <= p.leg_overlap < 1:
            raise ValueError("leg_overlap must be in [0, 1)")
        if min(p.assemble_slowdown, p.morph_slowdown, p.arrival_slowdown) < 1:
            raise ValueError("assemble_slowdown, morph_slowdown and arrival_slowdown must be at least 1")
        for name in ("plan_dt", "seconds_per_metre", "max_accel", "max_speed", "break_radius"):
            if getattr(p, name) <= 0:
                raise ValueError(f"{name} must be positive")
        return p
