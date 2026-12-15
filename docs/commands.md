# Command book

Every command we run, sim and lab, one line each. Copy-paste from the workspace root
`~/Documents/robotica_avanzada/crazyflie_ws` unless a line says otherwise. The lab slot, in order, is in
[`lab-commands.md`](lab-commands.md); the overview is in the [README](../README.md). Times are on Juan's desktop (Humble,
12 cores); the sim runs slower than real time, so sim times are wall time.

## Every new terminal

```bash
cd ~/Documents/robotica_avanzada/crazyflie_ws && source src/krazy8/scripts/env.sh
```
ROS, the venv, the firmware bindings and `install/`; prints nothing. It does not set the domain.

```bash
export ROS_DOMAIN_ID=42
```
Any number of your own for sim runs (every terminal of one run the same); in the lab, the lab's own.

```bash
export ROS_LOCALHOST_ONLY=1
```
Humble, sim runs only: keep the run on this computer. Jazzy: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` instead.
**The lab gets new terminals**, never one used for the sim (or the other way round): in the lab neither variable may be
set, and the lab's Fast DDS profile must be (`FASTRTPS_DEFAULT_PROFILES_FILE`, its IP checked against `ip -4 addr`);
a sim terminal must not have the profile. The lab's terminal setup: [`lab-commands.md`](lab-commands.md) step 1.

## Build and tests

```bash
python -m colcon build --packages-up-to krazy8_bringup crazyflie crazyflie_sim && source src/krazy8/scripts/env.sh
```
Builds our packages and the sim (`Summary: 11 packages finished`), then loads the new `install/`. About 6 s when
little changed.

```bash
python3 -m pytest -q src/krazy8/krazy8_core src/krazy8/krazy8_control src/krazy8/krazy8_bringup src/krazy8/krazy8_sim
```
The full suite: `156 passed`, about 8 s.

```bash
PYTHONPATH=src/krazy8/krazy8_core python3 -m pytest -q src/krazy8/krazy8_core
```
Only the core (plan and rule checks): `52 passed`, under 1 s. Needs numpy and pytest, not ROS: it also runs with only
the venv (`source .venv/bin/activate && export PYTHONNOUSERSITE=1` instead of `env.sh`).

```bash
python3 -m pytest -q src/krazy8/krazy8_control/test/test_planner_origins.py
```
One test file: `2 passed`, about 2 s.

```bash
python3 -m pytest -q "src/krazy8/krazy8_control/test/test_planner_origins.py::test_the_commander_hover_point_is_start_based"
```
One test (`file::name`; or `-k <part of the name>`): `1 passed`.

## Sim flights

Each launch ends with Ctrl-C, or by itself when the checker has printed its table (`check:=true`, the default).

```bash
ros2 launch krazy8_bringup sim.launch.py
```
The whole activity: levels 1, 2, 3 in a row (cf1; cf1, cf2; cf1, cf2, cf3), scenario `moving`, RViz, checker. Last
line `REQUIREMENTS: PASS`. About 7 min. At the very end `crazyflie_server` may print a traceback
(`rcl_shutdown already called`) and "process has died": a shutdown race in the sim server, after the verdict, harmless.

```bash
ros2 launch krazy8_bringup sim.launch.py levels:=1 scenario:=cross rviz:=false
```
The smoke test: level 1 alone, through `cross`'s one window. Ends `mission: LAND -> DONE` and `REQUIREMENTS: PASS`.
About 2 min.

```bash
ros2 launch krazy8_bringup sim.launch.py levels:=2 scenario:=same_side rviz:=false check:=false
```
Shows the other arguments. `levels:=` is the levels to fly, in order (`2`, `1,3`, `1,2,3`); level N flies the first N
drones. `check:=false` leaves the checker out (the launch then runs until Ctrl-C). About 2 min to `DONE`.

The scenarios (`scenario:=`, files in `krazy8_bringup/config/scenarios/`; the drones start at x, y = -1.8, -1.8 and
nearby; the goal is x 1.7, y 0, z 1):
- `moving` (default): the goal is across the wall; the window moves between levels (level 2 sideways and up, level 3
  again and turned 15 degrees).
- `cross`: the goal is across the wall; one window at x 0, z 1 for every level.
- `same_side`: the goal (x -1.0) is on the drones' side: no crossing.

The verdict: the checker prints a table per level (rule, PASS/FAIL, measured, limit, note) when the mission reaches
`DONE` or `ABORTED`, then the launch shuts down and its last line is `REQUIREMENTS: PASS` (every rule of every level
passed) or `REQUIREMENTS: FAIL (requirements_checker exit code 1)` (a rule failed, or the run was stopped before the
end). The same table as a CSV, one file per run:

```bash
ls -t ~/.ros/krazy8_checks/ | head -3
```
The newest CSVs first.

```bash
column -s, -t < ~/.ros/krazy8_checks/$(ls -t ~/.ros/krazy8_checks/ | head -1)
```
The newest one as a table: one row per level and rule (`verdict` PASS, FAIL or N/A, the worst value, the limit, when,
which drones).

The level loop: every drone exists from the start; level N flies the first N and the others stay on the floor, never
commanded. Each level plans with the window where it is then and refuses a window pose older than `window_max_age`
(`planner.yaml`). An emergency in any level ends the run (`ABORTED`); after the last level the mission is `DONE`.

Between levels the mission waits in `BETWEEN` (drones on the floor) for `next_level_wait` s (`mission.yaml`: 3 s in
the sim, 0 = wait for a person, as in the lab). In another terminal:

```bash
ros2 service call /krazy8/next_level std_srvs/srv/Trigger
```
Starts the next level now: `success=True`. Outside `BETWEEN` (and `WAIT_GOAL`): `success=False, message='not between
levels ...'`.

The goal clicked in RViz, as in the lab (`goal:=rviz`, needs RViz):

```bash
ros2 launch krazy8_bringup sim.launch.py levels:=1 goal:=rviz
```
The scenario's window and starts, not its goal: the mission logs `IDLE -> WAIT_GOAL (click 2D Goal Pose in RViz)` and
waits, drones on the floor; RViz shows `WAIT_GOAL, level 1` above the room and the green floor rectangle where a goal
may go. In RViz pick **2D Goal Pose** and click on the floor: the level starts (`goal_click_node: goal (x, y, 1.00) from a
click`). Without a screen, the same message RViz sends, in another terminal:

```bash
ros2 topic pub --once -w 1 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: world}, pose: {position: {x: 1.7, y: 0.0, z: 0.0}}}"
```
A click while the mission waits (`WAIT_GOAL`, or `BETWEEN` after a level) sets the goal at `goal_height` 1.0 m
(`goal_click.yaml`) and starts the level. A goal the planner refuses (x 1.95: `mission: refused: room ...`) puts the
mission back in `WAIT_GOAL`; nobody takes off. Any other time: `click (...) ignored: the mission is HOLD, not waiting
for a goal`. With `goal:=rviz` `BETWEEN` waits for a click (or `next_level`, which keeps the last goal), whatever
`next_level_wait` says.

## Plans without flying

```bash
ros2 launch krazy8_bringup plan.launch.py level:=3 scenario:=cross
```
The scenario (window, goal, three parked drones on `/poses`) and the planner only; no drone flies. `level:=1|2|3`,
`scenario:=` as above. Runs until Ctrl-C.

```bash
ros2 service call /krazy8/make_plan krazy8_msgs/srv/Plan "{drone_names: [cf1, cf2, cf3]}"
```
In another terminal: `ok=True` and the plan goes out on `/krazy8/plan`. Right after the launch it answers
`no steady origin yet`: call again after 2 s. For `level:=1`, `{drone_names: [cf1]}`.

```bash
ros2 topic echo --once /krazy8/plan --field plan_id
```
The id of the latest plan (latched), a number.

```bash
python3 -c "import mpl_toolkits, runpy, sys, sysconfig; mpl_toolkits.__path__.insert(0, sysconfig.get_paths()['purelib'] + '/mpl_toolkits'); sys.argv = sys.argv[1:]; runpy.run_path(sys.argv[0], run_name='__main__')" src/krazy8/krazy8_core/tools/plot_plan.py /tmp/krazy8_plots 3
```
Plots the 3-drone example plan (`krazy8_core/config/example.yaml`): prints `3 drones, 946 samples, 18.90 s; 0
violations` and writes `plan_3d.png` and `plan_time.png` to `/tmp/krazy8_plots`. About 1 s. The plain
`python3 src/krazy8/krazy8_core/tools/plot_plan.py /tmp/krazy8_plots 3` fails on Ubuntu 22.04 with
`Unknown projection '3d'` (the system's old `mpl_toolkits` shadows the venv's); the line above puts the venv's first.

```bash
python3 src/krazy8/krazy8_core/tools/animate_plan.py /tmp/krazy8_plots/plan.gif 3
```
A GIF of the plan (top and side view) for 3 drones: `/tmp/krazy8_plots/plan.gif`, about 25 s. It works with the plain
command (no 3D axes); the `Unable to import Axes3D` warning it prints is harmless.

## Watching a run

In another terminal (same domain) while a sim or lab launch runs.

```bash
ros2 topic echo /krazy8/mission_status
```
The mission's state on every change (`IDLE`, `WAIT_GOAL` with `goal:=rviz`, `PLANNING`, `TAKEOFF`, `REPLAN`, `STREAM`, `OUTBOUND`, `HOLD`, `RETURN`,
`LAND`, `BETWEEN`, `DONE`, `ABORTED`), the level and its drones.

```bash
ros2 topic echo /krazy8/commander_state
```
The commander's mode per drone (0 idle, 1 high-level, 2 streaming, 3 emergency) and why it last changed, 10 times a
second (add `--once` for one).

```bash
ros2 topic echo /krazy8/safety_event
```
Prints nothing until a safety trigger fires (once per flight): the trigger, the drones, the value, the limit and a text.

```bash
ros2 topic hz /poses
```
The mocap poses: 100-120 Hz in the lab. In the sim 50 Hz of sim time (`sim_pose.yaml`), which `hz` (wall time) shows
as about 10 Hz: the sim (3 drones, even when one flies) runs at about a fifth of real time.

```bash
ros2 topic hz /cf1/cmd_full_state
```
The setpoints we stream to cf1 while it is `STREAMING` (nothing otherwise): 50 Hz of sim time (about 10 Hz
wall in the sim, as `/poses`).

```bash
ros2 node list
```
Our nodes (`commander_node`, `follower_node`, `mission_node`, `planner_node`, `safety_node`, `world_view_node`), plus
in the sim `crazyflie_server`, `scenario_node`, `sim_pose_node` and `requirements_checker`.

```bash
ros2 service list | grep -E "krazy8|cf1/(takeoff|land|notify)"
```
Our services (`/krazy8/make_plan`, `/krazy8/next_level`) and cf1's takeoff, land and notify services.

The checker by hand, for a run `sim.launch.py` does not start it (`check:=false`, a bag, the lab). Start it before the
drones take off (it takes their homes from the first steady poses):

```bash
cfg=$(ros2 pkg prefix krazy8_bringup)/share/krazy8_bringup/config; ros2 run krazy8_sim requirements_checker --ros-args --params-file $cfg/common.yaml --params-file $cfg/checker.yaml
```
Prints its table at `DONE` or `ABORTED` and exits 0 (all PASS) or 1. If it warns `no home for every drone`, it lost
the race for the homes (the mission takes off as soon as the planner has them): `wall`, `way_back` and `landing` then
say FAIL for that reason only; run again (`sim.launch.py` with `check:=true` starts it first). For a run without
`/clock` (the lab), use a copy of `checker.yaml` with `use_sim_time: false` (made as in the next section).

## Forcing things to see them work

A safety trigger, `pose_lost`: during a sim flight, stop the mocap publisher.

```bash
ps -eo pid,args | grep '[s]im_pose_node'
```
Its PID is the first number.

```bash
kill <pid>
```
After 0.2 s without poses the safety node fires `pose_lost`, the commander lands every flying drone (EMERGENCY), the
mission goes `ABORTED` and the checker says `FAIL`.

A checker FAIL: a stricter copy of `checker.yaml`, never the installed one (never loosen it to make a run pass).

```bash
cp $(ros2 pkg prefix krazy8_bringup)/share/krazy8_bringup/config/checker.yaml /tmp/checker_strict.yaml && sed -i 's/^    hold_tolerance: .*/    hold_tolerance: 0.001/' /tmp/checker_strict.yaml
```
A copy with the hold tolerance at 1 mm instead of 5 cm.

```bash
cfg=$(ros2 pkg prefix krazy8_bringup)/share/krazy8_bringup/config; ros2 run krazy8_sim requirements_checker --ros-args --params-file $cfg/common.yaml --params-file /tmp/checker_strict.yaml
```
Start it before a `check:=false` sim launch: `hold FAIL ... longest stay within 0.001 m of the goal`, every other rule
`PASS`, `REQUIREMENTS: FAIL`, exit 1.

The manual landing (the teacher's), while our nodes run:

```bash
ros2 topic pub --once -w 1 --keep-alive 2 /krazy8/safety_event krazy8_msgs/msg/SafetyEvent "{trigger: manual, text: 'manual landing'}" --qos-reliability reliable --qos-durability transient_local
```
A safety event by hand: the commander stops streaming and lands every flying drone (notify, then land, in
milliseconds), every drone goes `EMERGENCY` (`safety: manual landing`), the mission ends `ABORTED`. It waits for the
commander to subscribe (`-w 1`), stays 2 s for any late subscriber, then exits and leaves nothing behind: a later launch
gets no stale event. Before takeoff and after landing the commander ignores it.

If our nodes are dead or hung, the teacher uses **the lab's own landing or emergency stop**. Last resort only, the two
raw calls (the commander's values: `remain_valid_millisecs` 100, land at the drone's home z + `land_height` 0.0 over
`land_duration` 2 s; the home z is in the log's `start / home` line, about 0.05-0.075 in the lab, 0.0 in the sim):

```bash
ros2 service call /cf1/notify_setpoints_stop crazyflie_interfaces/srv/NotifySetpointsStop "{group_mask: 0, remain_valid_millisecs: 100}"
```
```bash
ros2 service call /cf1/land crazyflie_interfaces/srv/Land "{group_mask: 0, height: 0.0, duration: {sec: 2, nanosec: 0}}"
```
**Warning: between these two calls the motors are off and the drone falls** (the firmware flies a null setpoint
after the notify until a high-level command arrives). In the sim a 0.8 s gap dropped cf1 from 1.00 m to 0.67 m.
While our nodes run they do nothing at all: our 50 Hz stream cancels the land.

## The lab

The slot, in order: [`lab-commands.md`](lab-commands.md): new terminals with the lab's domain and Fast DDS profile (see the [README](../README.md#fly-it-in-the-lab)),
the bag (with `/rosout`) and the launch output (`tee`) saved in `~/Documents/robotica_avanzada/lab-logs/`, and
`arm:=true` (the commander arms each level's drones before its takeoff; a drone it cannot arm refuses the takeoff).

```bash
ros2 service call /cf1/arm crazyflie_interfaces/srv/Arm "{arm: true}"
```
Arms one drone by hand: only a fallback if the launch cannot (then `arm:=false`). The answer is empty; the lab's
server logs `[cf1] arm(1)`. The firmware disarms about 5 s after each landing.

Two checks without the lab:

```bash
ros2 launch krazy8_bringup real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0 rviz:=false
```
The lab launch with no lab and no poses (overlay `lab.example`): every node starts, the goal is logged, the mission
stays in `IDLE`. Ctrl-C ends it.

```bash
ros2 launch krazy8_bringup real.launch.py drones:=cf3 levels:=1 goal:=rviz
```
The lab's way: RViz opens, `goal_click_node` starts instead of `goal_node`, and once the poses arrive the mission waits
in `WAIT_GOAL` for a click on 2D Goal Pose. With no lab it stays in `IDLE` (no poses). `goal:=rviz rviz:=false` is
refused at launch.

The bag replay dry run: a bag of the lab's mocap (any bag with `/poses` and the window body) in one terminal, our nodes
on wall time in another.

```bash
ros2 bag play <bag> --topics /poses
```
Replays only the mocap's `/poses` (a bag is never in git; record one at the lab with `ros2 bag record /poses`). Use `ROS_LOCALHOST_ONLY=1` and your own domain.

```bash
ros2 launch krazy8_bringup real.launch.py drones:=cf3 levels:=1 goal:=0.8,1.2,1.0 rviz:=false
```
Started within 2 s of the bag: the planner logs the window it read and `start / home: cf3 [...]`, `plan 1 published`, then `TAKEOFF -> ABORTED (... no takeoff service yet: ['cf3'])` (no
Crazyswarm2 server): nothing flies. Ctrl-C ends it. The goal must be across the bag's window: a goal on the wrong
side of its wall is refused (`plan refused: wall`).

## Cleaning up

```bash
ps -eo pid,args | grep -E '[k]razy8|[c]razyflie_server|[r]os2 (launch|run|bag|topic)'
```
Anything left from a run, PID first. Empty means clean.

```bash
kill <pid>
```
Stops one of them; `kill -INT <pid>` for a `ros2 launch` (like Ctrl-C). Never `pkill -f` or `killall`: they match
other sessions' processes and your own shell.

```bash
ros2 daemon stop
```
Stops the ROS 2 CLI daemon (it caches the graph; restart it after changing the domain or the localhost variable).
