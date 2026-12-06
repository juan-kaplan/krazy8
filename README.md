# crazy8

Final project of a robotics course: a swarm of 1 to 3 Crazyflies takes off, flies to a goal (through a window in a
virtual wall if the goal is on the other side), hovers 2 s and comes back. This repo holds every package of the
project, built together in one colcon workspace.

| Package | What it is |
| --- | --- |
| [`crazy8_core`](crazy8_core) | Pure Python (numpy, no ROS): builds the mission plan and checks it against every rule. |

## Tests

```bash
cd crazy8_core && PYTHONNOUSERSITE=1 python3 -m pytest -q
```

## Plot a plan

Writes `plan_3d.png` and `plan_time.png` to a folder outside the repo and prints the rule checks:

```bash
cd crazy8_core && PYTHONNOUSERSITE=1 python3 tools/plot_plan.py /path/to/out 3
```

## Build

From the workspace root: `colcon build --packages-select crazy8_core`.
