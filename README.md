<p align="center">
  <img src="docs/krazy-8.webp" width="250" alt="Krazy-8, the character, in a nod to the project name">
  <br>
  <sub>Krazy-8: the name is a nod to the character.</sub>
</p>

# Krazy-8

One to three [Crazyflie](https://www.bitcraze.io/products/crazyflie-2-1/) drones fly a round trip in formation,
crossing a virtual wall through a window.

![Three drones crossing the window: top view and side view](docs/plan.gif)

## What it does

The mission, for 1, 2 or 3 drones: take off, fly to a goal, hover for 2 s, fly back and land where they started. If the
goal is on the other side of a virtual wall, the only way across is a round window in it.

The planner builds the whole plan offline and checks every sample of it against these rules:

- **Formation:** with 2 or 3 drones, neighbours stay in a distance band (0.25 to 0.30 m) while flying together; the
  formation is dropped for takeoff, landing and the window crossing (the drones cross in a line).
- **Window:** the line passes through the window along its axis and keeps clear of the wall plane everywhere else.
- **Height:** never below 0.50 m once airborne.
- **Room:** every drone stays inside the 4 x 4 x 2 m room.
- **Separation:** drones never get closer than 0.15 m, and no drone flies directly under another (downwash).

A plan that breaks any rule is rejected with a readable reason and nothing is published.

## Status

| Part | State |
| --- | --- |
| Plan generation and rule checks | Works. 48 unit tests, 0 violations for 1, 2 and 3 drones. |
| Plot and GIF tools | Work. |
| Planner node (`/krazy8/make_plan`, `/krazy8/plan`) | Works, run with the scenario node. |
| Scenario node (window, origins and goal as poses) | Works. |
| Simulated flight | Not built yet. |
| Commander (takeoff, land, emergency land) | Not built yet. |
| Trajectory follower | Not built yet. |
| Safety monitor | Not built yet. |
| Real flight | Not built yet. |

## Requirements

- Ubuntu 22.04 with ROS 2 Humble (tested).
- Ubuntu 24.04 with ROS 2 Jazzy (supported by design, not tested yet).
- Python 3 with numpy. matplotlib, Pillow and PyYAML are only needed by the tools.

## Quick start

Clone into the `src/` folder of a colcon workspace, then build from the workspace root:

```bash
mkdir -p ~/krazy8_ws/src && cd ~/krazy8_ws/src
git clone <repo-url> krazy8
cd ~/krazy8_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to krazy8_bringup
source install/setup.bash
```

Run the tests:

```bash
cd src/krazy8
PYTHONNOUSERSITE=1 python3 -m pytest -q krazy8_core krazy8_control krazy8_bringup
```

Plot a plan for 3 drones (writes `plan_3d.png` and `plan_time.png` to `/tmp/krazy8_plots` and prints the rule checks):

```bash
cd krazy8_core
PYTHONNOUSERSITE=1 python3 tools/plot_plan.py /tmp/krazy8_plots 3
```

Make the GIF above:

```bash
PYTHONNOUSERSITE=1 python3 tools/animate_plan.py /tmp/krazy8_plots/plan.gif 3
```

Start the scenario and the planner (level = number of drones; scenario `cross` or `same_side`):

```bash
ros2 launch krazy8_bringup plan.launch.py level:=3 scenario:=cross
```

In another terminal (source the workspace first), ask for a plan. The empty request starts each drone 0.5 m above its
origin. On `ok=True` the plan is published, latched, on `/krazy8/plan`; otherwise `violations` says why. Right after
the launch it says `no pose yet`: the scenario has not published yet, so wait a second and call again:

```bash
ros2 service call /krazy8/make_plan krazy8_msgs/srv/Plan "{}"
```

```bash
ros2 topic echo --once /krazy8/plan --field plan_id
```

## Packages

| Package | What it is |
| --- | --- |
| [`krazy8_core`](krazy8_core) | Pure Python (numpy, no ROS): builds the mission plan and checks it against every rule. Plot tools. |
| [`krazy8_msgs`](krazy8_msgs) | Interfaces: the `Trajectory` plan message and the `Plan` service that asks for it. |
| [`krazy8_control`](krazy8_control) | Flight nodes. For now the planner: answers the `Plan` service and publishes the plan. |
| [`krazy8_sim`](krazy8_sim) | Sim-only nodes. For now the scenario: publishes the window, origins and goal as poses. |
| [`krazy8_bringup`](krazy8_bringup) | Launch files and the configs the nodes run with. |

## Configuration

- The values live in [`krazy8_bringup/config/`](krazy8_bringup/config): `common.yaml` (drone names and topic names),
  `planner.yaml` (every number the planner uses) and `scenarios/` (window pose, origins and goal).
- Every value of the mission is a parameter: room, heights, wall, window, formation, speeds, hold time. Nothing is
  hard-coded in the nodes.
- Pick the number of drones with `level:=1|2|3` and the scenario with `scenario:=cross|same_side` (a file name in
  `config/scenarios/`; add your own there).
- [`krazy8_core/config/example.yaml`](krazy8_core/config/example.yaml) holds the same values as `planner.yaml`, as a
  fixture for the core's tests and plot tools: change both together.

## Layout

What exists today:

```mermaid
flowchart LR
    S[scenario_node] -->|/window/pose| P[planner_node]
    S -->|/goal/pose| P
    S -->|/cfN/origin| P
    C([client]) -->|"service /krazy8/make_plan"| P
    P -->|"/krazy8/plan (latched)"| O([future follower])
```
