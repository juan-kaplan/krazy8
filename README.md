# krazy8

Final project of a robotics course: a swarm of 1 to 3 Crazyflies takes off, flies to a goal (through a window in a
virtual wall if the goal is on the other side), hovers 2 s and comes back. This repo holds every package of the
project, built together in one colcon workspace.

| Package | What it is |
| --- | --- |
| [`krazy8_core`](krazy8_core) | Pure Python (numpy, no ROS): builds the mission plan and checks it against every rule. |
| [`krazy8_msgs`](krazy8_msgs) | Interfaces: the `Trajectory` plan message and the `Plan` service that asks for it. |
| [`krazy8_control`](krazy8_control) | Flight nodes. For now the planner: answers the `Plan` service and publishes the plan, latched. |
| [`krazy8_sim`](krazy8_sim) | Sim-only nodes. For now the scenario: publishes the window, origins and goal as the lab will. |
| [`krazy8_bringup`](krazy8_bringup) | Launch files and the configs the nodes run with (`config/planner.yaml`, `config/scenarios/`). |

## Tests

```bash
cd krazy8_core && PYTHONNOUSERSITE=1 python3 -m pytest -q
```

The same in `krazy8_control` and `krazy8_bringup` (after building and sourcing the workspace).

## Plot a plan

Writes `plan_3d.png` and `plan_time.png` to a folder outside the repo and prints the rule checks:

```bash
cd krazy8_core && PYTHONNOUSERSITE=1 python3 tools/plot_plan.py /path/to/out 3
```

## Plan on the ROS graph

Start the scenario and the planner for 1, 2 or 3 drones, with a crossing (`cross`) or a goal on the starting side
(`same_side`):

```bash
ros2 launch krazy8_bringup plan.launch.py level:=3 scenario:=cross
```

Ask for a plan (empty request: each drone starts 0.5 m above its origin). On `ok: true` the plan is published
latched on `/krazy8/plan`; otherwise `violations` says why and nothing is published:

```bash
ros2 service call /krazy8/make_plan krazy8_msgs/srv/Plan "{}"
```

```bash
ros2 topic echo --once /krazy8/plan --field plan_id
```

`krazy8_bringup/config/planner.yaml` is what the nodes run with; `krazy8_core/config/example.yaml` holds the same
values as a fixture for the core's tests and plot tools, so change both together.

## Build

From the workspace root: `colcon build --packages-up-to krazy8_bringup`.
