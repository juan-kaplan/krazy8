# Checklist: Krazy-8 on ROS 2 Jazzy (Ubuntu 24.04)

Everything here was written on Humble (Ubuntu 22.04) and **has not been run on Jazzy**: the code uses only APIs common to
both, but the steps below are the first real check. Anything that fails is a finding: note the command and the output.
The numbers in "works" are the ones measured on Humble.

1. **Clone and dependencies** (a fresh workspace; `~/krazy8_ws` as an example):
   ```bash
   mkdir -p ~/krazy8_ws/src && cd ~/krazy8_ws/src
   git clone https://github.com/juan-kaplan/krazy8.git
   cd ~/krazy8_ws
   vcs import --recursive src/deps < src/krazy8/deps.repos
   ```
   Works: `src/deps` holds `crazyswarm2`, `motion_capture_tracking` and `crazyflie-firmware` at the pinned commits.
2. **Python environment and sim patch** (as in the README's Quick start):
   ```bash
   uv venv --system-site-packages .venv
   uv pip install --python .venv/bin/python -r src/krazy8/requirements.txt swig
   src/krazy8/scripts/apply_sim_patch.sh
   touch src/deps/crazyflie-firmware/COLCON_IGNORE
   (source .venv/bin/activate && cd src/deps/crazyflie-firmware && make bindings_python)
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
   Works: all pass (97 on Humble at B9). Not checked on Jazzy: `pytest<8` against Jazzy's `launch_testing` plugin.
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
