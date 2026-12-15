# Checklist: Krazy-8 on ROS 2 Jazzy (Ubuntu 24.04)

Written on Humble (Ubuntu 22.04), then run on Jazzy (Ubuntu 24.04) on 2026-12-12 (see "Results on Jazzy" at the end).
Anything that fails is a finding: note the command and the output. The numbers in "works" are the ones measured on Humble.

1. **Clone and dependencies** (a fresh workspace; `~/krazy8_ws` as an example):
   ```bash
   mkdir -p ~/krazy8_ws/src/deps && cd ~/krazy8_ws/src
   git clone https://github.com/juan-kaplan/krazy8.git
   cd ~/krazy8_ws
   vcs import --recursive src/deps < src/krazy8/deps.repos   # a few minutes
   ```
   Works: `src/deps` holds `crazyswarm2`, `motion_capture_tracking` and `crazyflie-firmware` at the pinned commits.
2. **Python environment and sim patch** (as in the README's Quick start):
   ```bash
   uv venv --python /usr/bin/python3 --system-site-packages .venv
   uv pip install --python .venv/bin/python -r src/krazy8/requirements.txt swig "setuptools>=64" "transforms3d>=0.4.2"
   src/krazy8/scripts/apply_sim_patch.sh
   touch src/deps/crazyflie-firmware/COLCON_IGNORE
   (source .venv/bin/activate && export PYTHONNOUSERSITE=1 && cd src/deps/crazyflie-firmware && make cf2_defconfig && make bindings_python)
   ```
   Works: the patch applies without rejects (if the pinned Crazyswarm2 does not build on Jazzy, that is the first
   thing to report) and `make bindings_python` ends without an error. Not checked on Jazzy: the Python version of
   Ubuntu 24.04 is 3.12, so check that `numpy<2` and `pytest<8` from `requirements.txt` install there.
3. **Build** (fresh shell; `env.sh` picks the one ROS in `/opt/ros`):
   ```bash
   source src/krazy8/scripts/env.sh
   python -m colcon build --packages-up-to krazy8_bringup crazyflie crazyflie_sim
   source src/krazy8/scripts/env.sh
   ```
   Works: every package ends `Finished`, none `Failed`.
4. **Tests:**
   ```bash
   cd src/krazy8
   PYTHONNOUSERSITE=1 python3 -m pytest -q krazy8_core krazy8_control krazy8_bringup krazy8_sim
   ```
   Works: all pass (156 on Humble now). Not checked on Jazzy: `pytest<8` against Jazzy's `launch_testing` plugin.
5. **One sim run** (`ROS_DOMAIN_ID` of your choice, a free one):
   ```bash
   export ROS_DOMAIN_ID=52 ROS_LOCALHOST_ONLY=1
   ros2 launch krazy8_bringup sim.launch.py levels:=1 scenario:=cross rviz:=false
   ```
   Works: the log shows `mission ... -> DONE` (about 2 minutes of wall time on Humble, slower on a slower machine), no line
   with `Traceback`, no `safety` emergency, and Ctrl-C ends every process (no `rcl_shutdown already called`).
   With RViz (`rviz:=true`): the room, the wall with the window, the plan and the drones appear.
6. **Real-lab launch, no drones** (checks the lab launch on Jazzy without any server): run
   `ros2 launch krazy8_bringup real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0 rviz:=false` and see
   "Flying in the lab" in the README. Works: the nodes start, `goal_node` logs
   the goal it publishes, the mission waits in `IDLE` (nothing publishes `/poses`), and Ctrl-C ends every process with
   `process has finished cleanly`, no traceback.

## Results on Jazzy (laptop `destroyer-laptop`, 2026-12-12, `main` at `3bce655`)

- Build: 11 packages, no failures. The sim patch had changed on `main` after the first Jazzy setup: the old one was
  reversed and the current one applied (`scripts/apply_sim_patch.sh` then says "already applied").
- Tests: 117 passed, 1 failed (`krazy8_control/test/test_planner_origins.py`, 118 on Humble). It fails often on Jazzy
  (3 of 3 full runs, 2 of 5 alone) and passed 6 of 6 when the test waits 2 s after moving the fake drone instead of
  0.6 s: a timing sensitivity of the test, not a planner error. Not fixed here.
- Sim, `levels:=1,2,3 scenario:=moving rviz:=false`: `REQUIREMENTS: PASS`, no traceback. Worst values: formation
  0.284 m (limit 0.30), separation 0.206 m (limit 0.15), wall clearance 0.022 m at level 1. The `cross` scenario was
  not run on this laptop.
- Step 6 (lab launch, no drones): nodes start, `goal_node` logs the goal, the mission waits in `IDLE`, Ctrl-C on a
  pseudo-terminal ends every node with "finished cleanly", no traceback. With `lab:=config/lab` (made from
  `lab.example`) `ros2 param get` returns the file values (`window_radius` 0.2286, `window_normal_axis` x,
  `next_level_wait` 0.0, goal `publish_rate` 1.0).
- Not run here: RViz, the real lab bag, the Ctrl-C test inside a `levels:=2 scenario:=cross` run, `cross`.
