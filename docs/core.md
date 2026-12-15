# Core library and tools

Pure Python (numpy, no ROS) in `krazy8_core`, plus the sim's measured-rules module. The nodes that use them are in
[`nodes.md`](nodes.md).

Frame and units: world frame (Motive), z up; lengths in metres, times in seconds, angles in radians.

## params (`krazy8_core/params.py`)

Every value of the mission and every tuning value, in one dataclass. There are no defaults in the code:
`config/example.yaml` is the one place the values live.

## geometry (`krazy8_core/geometry.py`)

The window and the wall it is in. The window pose (translation + quaternion x, y, z, w, world frame) gives the centre and
a rotation. The wall normal is the column of that rotation named by `window_normal_axis`. The wall plane goes through the
centre perpendicular to the normal; the window axis is the line through the centre along the normal. Functions take points
of shape (..., 3).

## profile (`krazy8_core/profile.py`)

Minimum-jerk timing of a straight leg. A leg moves a drone by a shift d: p(t) = p0 + s(tau) d with
tau = (t - t0) / T clipped to [0, 1] and s = 10 tau^3 - 15 tau^4 + 6 tau^5. It starts and ends with zero velocity and
acceleration; the peak speed is 1.875 L / T and the peak acceleration 10/sqrt(3) L / T^2 (L = |d|). Legs are added (see
`plan.py`), so overlapping legs give a motion that does not stop between them.

## formation (`krazy8_core/formation.py`)

Where each drone sits around the group centre, and how the formation turns into the line for the window.

Offsets are in the world frame (they do not turn with the direction of travel); the formation only turns by
`formation_yaw`. One drone: a point. Two: a pair `formation_side` apart. Three: an equilateral triangle. All slots are at
the same height, so no drone is below another.

Through the window the drones fly in a line along the horizontal part of the wall normal, `line_spacing` apart, the drone
furthest along the direction of travel first (nearest the window). Each drone goes from its slot to its place in the line
on a straight minimum-jerk leg, so the offsets interpolate linearly. Ordering the line by the triangle's own projection
keeps every pair's distance above a*b / sqrt(a^2 + b^2) on the way (a, b: the pair's distance in triangle and in line).

## plan (`krazy8_core/plan.py`)

The whole mission as sampled trajectories, one per drone. A flight is a list of legs, each a shift of every drone (minimum
jerk, `profile.py`). A leg starts when the previous one has `leg_overlap` of the shorter of the two legs' times left, so
the drones do not stop between legs: a drone's position is its start plus the sum of its legs' progress, which keeps
position, velocity and acceleration continuous. The drones are at rest only at the start, during the hold and at the end.

```
assemble -> [formation -> morph -> cross -> morph -> formation] -> hold -> [same back] -> disassemble
```

The bracket is only there when the group centre starts and ends on different sides of the wall: the group goes to a point
on the window axis, runs along the axis while each drone moves to its place in the line (`morph`), crosses through the
window centre as a line to the other side, and dissolves the line the same way. The line is formed at the approach point,
`approach_distance` from the wall plane (the group centre; the lead drone is `line_spacing` ahead of it). Without a
crossing the bracket is a single `formation` leg.

A sample is labelled `formation` only while the shape is settled: after every shape-changing leg so far has finished and
before the next one starts. Otherwise it has the label of the latest shape-changing leg started.

Velocity and acceleration are `np.gradient` of the sampled positions (`np.gradient` is central, so the plan is
self-consistent at its own sample rate, which is what the checks and the follower see).

Assumptions (the mission statement leaves them open): the goal is one point for the whole group, which holds at goal + slots; the group
is on one side of the wall (judged by its centroid).

## checks (`krazy8_core/checks.py`)

Every rule of the mission, checked on every sample of a plan. `check_plan` never raises and never repairs: it returns
the violations and the caller rejects the plan. A rule that fails on several samples gives one violation: the worst
sample.

## requirements (`krazy8_sim/requirements.py`)

The mission's rules, computed on what the drones actually flew (measured poses). No ROS. The rules, per level: `room`, `min_height` (outside takeoff and landing), `wall` (inside the wall's slab a drone must be within the window opening; "no crossing needed" when the goal and the origin share a side), `separation`, `formation` (only while the plan's label is `formation` or `hold`), `downwash`, `hold` (2 s at the goal), `way_back` (0.50 m above the origin), `landing` (on the origin), `pose_gap`, `safety_event` (no safety event or EMERGENCY), and the level reaching its end. Every limit is in `krazy8_bringup/config/checker.yaml`, with where it comes from; the CSV goes to `out_dir` (default `~/.ros/krazy8_checks/`; `use_sim_time: false` for a run without `/clock`). A `Level` is the record of one
level of the mission; `check_level` gives one `Result` per rule. The rules never use `krazy8_core.checks` (the planner's
own checks): a bug there must not hide itself in the verdict. Verdicts: PASS, FAIL, N/A (the rule does not apply, e.g.
formation with one drone). A rule that needs data the run lacks (home, window, goal) FAILS: a missing input is never a
pass.

## Tools (`krazy8_core/tools/`)

```bash
python3 tools/plot_plan.py OUT_DIR [N] [params.yaml] [mission.yaml]     # builds the example plan, prints its rule checks
python3 tools/animate_plan.py OUT.gif [N] [params.yaml] [mission.yaml]  # top view (wall, window, drones, trails) + side view (x-z)
```

`plot_plan.py` writes `OUT_DIR/plan_3d.png` and `OUT_DIR/plan_time.png`. N drones (default 3), the first N origins of the
mission file.
