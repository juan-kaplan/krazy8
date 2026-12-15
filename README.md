<p align="center">
  <img src="docs/krazy-8.webp" width="250" alt="Krazy-8, the character, in a nod to the project name">
  <br>
  <sub>Krazy-8</sub>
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
| Scenario node (window and goal as poses; the drones' origins are their own start poses) | Works. |
| Simulated takeoff and landing | Works: `sim.launch.py` flies 1 to 3 drones in Crazyswarm2's sim (hover about 2 mm off the target). |
| Commander (takeoff, streaming, land, mission-lost, setpoints-lost and safety landing) | Works. |
| Mission (plan check, takeoff, replan from the hover points, outbound, hold, return, land) | Works in the sim for 1 to 3 drones. |
| Levels in a row (level 1, 2, 3 in one launch, the window moving between them) | Works in the sim. |
| World view in RViz (room, wall, window, plan, drones) | Works. |
| Trajectory follower (50 Hz full-state setpoints, shared clock that slows for a lagging drone) | Works in the sim. |
| Safety node (six triggers, red reason in RViz, backup landing if the commander dies) | Works in the sim. |
| Real flight | Not built yet. |

## Safety

The safety node watches every flight (it is armed while a drone is in `HIGH_LEVEL` or `STREAMING`). The first trigger
that fires publishes one latched `/krazy8/safety_event` (the trigger, the drones, the value, the limit and a text); the
commander then stops streaming, lands every drone and goes to `EMERGENCY` with the reason. The safety node and the
commander log it as an error, and RViz shows it as a red text above the room. There is no replanning in flight, and the
motors-off `emergency` service is never used. The mission learns about it from the commander's state and goes `ABORTED`.

| Trigger | Fires when | Value in `safety.yaml` |
| --- | --- | --- |
| `wall` | a drone's body touches the wall (outside the window opening) | `wall_margin` 0 m |
| `room` | a drone's centre is outside the room | `room_margin` 0.10 m |
| `pose_lost` | no pose from a drone for too long | `pose_timeout` 0.2 s |
| `separation` | two drones are closer than the limit | `min_separation` 0.15 m |
| `tracking` | a drone is far from the setpoint streamed to it (only while `STREAMING`) | `max_tracking_error` 0.30 m |
| `tilt` | a drone's body is tilted too much | `max_tilt` 0.70 rad (40 deg) |

Each one has a `check_*` flag. Minimum height is not a trigger: the planner enforces it. Normal sim flights stay well
clear of the limits (they reach 0.11 m tracking error and 0.42 rad tilt).

If the commander itself dies, nothing would land the drones (a hovering one stays up; a streaming one falls when the
firmware cuts the motors after 2 s without setpoints). So when `/krazy8/commander_state` is silent for
`commander_timeout` (1 s) while the last state had a drone flying, the safety node calls `/<name>/land` and, after
streaming, `/<name>/notify_setpoints_stop` on every drone itself, once. It is the one case where the commander is not
the only node that talks to the drones.

## Requirements

- Ubuntu 22.04 with ROS 2 Humble (tested).
- Ubuntu 24.04 with ROS 2 Jazzy (tested; the lab's own stack runs Jazzy).
- Python 3 with numpy. matplotlib, Pillow and PyYAML are only needed by the tools.

## Quick start

Every command we run, sim and lab, one line each: [`docs/commands.md`](docs/commands.md).

Clone into the `src/` folder of a colcon workspace and get the dependencies (Crazyswarm2, motion capture tracking and
the Crazyflie firmware, pinned in `deps.repos`):

```bash
mkdir -p ~/krazy8_ws/src/deps && cd ~/krazy8_ws/src
git clone https://github.com/juan-kaplan/krazy8.git
cd ~/krazy8_ws
vcs import --recursive src/deps < src/krazy8/deps.repos   # about 35 minutes
```

The sim needs a Python environment with system site packages (it has `rowan`; the firmware bindings need `swig`),
the sim patch and the firmware bindings:

```bash
uv venv --python /usr/bin/python3 --system-site-packages .venv   # else uv picks its own Python
uv pip install --python .venv/bin/python -r src/krazy8/requirements.txt swig
src/krazy8/scripts/apply_sim_patch.sh
touch src/deps/crazyflie-firmware/COLCON_IGNORE   # the firmware is not a ROS package
(source .venv/bin/activate && cd src/deps/crazyflie-firmware && make cf2_defconfig && make bindings_python)
```

If the firmware's CMSIS submodule fails to clone (`curl 56`), retry inside `src/deps/crazyflie-firmware` with
`git -c http.version=HTTP/1.1 submodule update --init --depth 1 vendor/CMSIS`.

Then, from the workspace root in a fresh shell, load the environment and build. `scripts/env.sh` sources the one ROS installed in `/opt/ros` (Humble or Jazzy),
the venv, the firmware bindings and `install/` (once it exists), and leaves `ROS_DOMAIN_ID` to you:

```bash
source src/krazy8/scripts/env.sh
python -m colcon build --packages-up-to krazy8_bringup crazyflie crazyflie_sim
source src/krazy8/scripts/env.sh
```

Run the tests:

```bash
cd src/krazy8
PYTHONNOUSERSITE=1 python3 -m pytest -q krazy8_core krazy8_control krazy8_bringup krazy8_sim
```

Fly the whole activity in the sim with one command (add `rviz:=false` to run without the window). The mission flies
level 1 (cf1), then level 2 (cf1, cf2), then level 3 (cf1, cf2, cf3). Each level is the full mission: check the plan,
take off, plan again from where the drones hover, fly out through the window, hold 2 s, fly back and land; every
state change is logged. The sim runs slower than real time, so the three levels take a long while. Ctrl-C stops
everything:

```bash
ros2 launch krazy8_bringup sim.launch.py
```

`levels:=2` flies level 2 alone, `levels:=1,3` skips level 2. The scenario `moving` (the default) moves the window
between levels; `scenario:=cross` keeps one window for all of them. `goal:=rviz` tries the lab's way to give the goal:
the scenario's goal is not used, the mission waits in `WAIT_GOAL` and a click on RViz's 2D Goal Pose starts each level
(see "Flying in the lab", step 4).

The level loop: every drone exists from the start; level N flies the first N and the others stay on the floor, never
commanded. After a landing the mission is in `BETWEEN` (the drones are on the floor, the window may move: the sim's
scenario moves it, in the lab a person does) and `/krazy8/mission_status` already names the next level. The next
level starts by itself after `next_level_wait` seconds (`mission.yaml`), or, when that is 0, when someone calls the
service (it is refused outside `BETWEEN`):

```bash
ros2 service call /krazy8/next_level std_srvs/srv/Trigger
```

Each level plans with the window where it is then (the planner logs the one it used) and refuses a window pose older
than `window_max_age` (`planner.yaml`). An emergency in any level lands the flying drones and ends the run: the mission
goes `ABORTED` and the next level never starts. After the last level the mission is `DONE`.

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

In another terminal (source the workspace first), ask for a plan. An empty `starts` starts each drone `takeoff_height` above its
origin (its own pose on the floor, taken once it has been still for a second). On `ok=True` the plan is published, latched, on `/krazy8/plan`; otherwise `violations` says why. Right after
the launch it says `no pose yet` or `no steady origin yet`: wait two seconds and call again:

```bash
ros2 service call /krazy8/make_plan krazy8_msgs/srv/Plan "{drone_names: [cf1, cf2, cf3]}"
```

```bash
ros2 topic echo --once /krazy8/plan --field plan_id
```

## Checking the requirements

`requirements_checker` (in `krazy8_sim`) watches a whole run on the measured poses, not on the plan, and when the
mission reaches `DONE` or `ABORTED` prints a PASS/FAIL table per level, writes a CSV (one row per level and rule) and
exits 0 if every rule passed in every level, 1 otherwise (also 1 on Ctrl-C before the end: the run was not finished).
It never uses the planner's own checks. `sim.launch.py` starts it with the sim (`check:=true`, the default; `check:=false`
leaves it out): when it has printed its table the launch shuts the sim down, and the **last line of `ros2 launch` is
`REQUIREMENTS: PASS` or `REQUIREMENTS: FAIL` with the checker's exit code** (the launch's own exit code stays 0; read the
line, or the CSV). To check a run that is not started by `sim.launch.py` (a bag replay, the lab launch), start it by hand
before the drones take off (their homes are the first steady poses), same `ROS_DOMAIN_ID`:

```bash
ros2 launch krazy8_bringup sim.launch.py rviz:=false check:=false
```

```bash
cfg=$(ros2 pkg prefix krazy8_bringup)/share/krazy8_bringup/config
ros2 run krazy8_sim requirements_checker --ros-args --params-file $cfg/common.yaml --params-file $cfg/checker.yaml
```

Rules per level: room, minimum height (outside takeoff and landing), the wall (inside the wall's slab a drone must be
within the window opening; "no crossing needed" when goal and ORIGEN share a side), separation, the formation band
(only while the plan's label is `formation` or `hold`), downwash, the 2 s hold, the way back (0.50 m above ORIGEN) and
the landing on ORIGEN, no pose gap, no safety event or EMERGENCY, and the level reaching its end. Every limit is in
[`config/checker.yaml`](krazy8_bringup/config/checker.yaml) with where it comes from. The CSV goes to
`out_dir` (default `~/.ros/krazy8_checks/`). Use `use_sim_time: false` in the yaml for a run without `/clock`.

## Flying in the lab

Flights only in assigned slots with a teacher. The lab runs Crazyswarm2 and the mocap on its ground station; we run
**our nodes only** (`real.launch.py`) on our computer, on the lab's ROS graph. How to join that graph (network, DDS
profile, domain) is in the lab handout: **see the lab handout**; none of it is in this repo. Not checked in a real
slot yet: the service names below follow the stock Crazyswarm2 (`/cfN/arm`, `/cfN/takeoff`, `/cfN/land`,
`/cfN/notify_setpoints_stop`, and we publish `/cfN/cmd_full_state`).

**Before the slot (once):** copy the template and edit it. `config/lab/` is git-ignored, so it is the place for anything
private; nothing about the network goes in tracked files.

```bash
cp -r src/krazy8/krazy8_bringup/config/lab.example src/krazy8/krazy8_bringup/config/lab
```

Each file there overlays the config file of the same name (`common.yaml`: drones and topics; `planner.yaml`: window
radius and normal axis; `commander.yaml`: `arm: true`; `mission.yaml`: `next_level_wait: 0`, a manual go between levels; `goal.yaml`: a fixed goal
for `goal_node`; a `goal_click.yaml` there would overlay the clicked goal's height, 1.0 m).
Every value has a comment with its source or "to confirm". If your own `config/lab/common.yaml` (git-ignored) still has a
`window_topic:` that points at another group's topic, delete that line: the default `/krazy8/window` is ours. The merged planner values also reach the safety node and
the world view.

**Making the Fast DDS profile.** The lab's mocap is only reachable through the laptop's wired adapter, and Fast DDS also
tries every other interface (wifi, virtual ones), so the profile limits DDS to the wired adapter plus loopback. Make it
once per network lease and keep it **outside the repo** (for example in your home folder); it holds this laptop's own IP.

1. Find the wired adapter's address: `ip -4 addr`. It is the adapter on the lab's cable, not wifi; its `inet` line is the
   address, without the `/prefix`. Write it down as `<laptop-wired-ip>`.
2. Write the file (a skeleton: replace the placeholder, nothing else is lab specific):
   ```xml
   <?xml version="1.0" encoding="UTF-8" ?>
   <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
     <transport_descriptors>
       <transport_descriptor>
         <transport_id>udp_wired</transport_id>
         <type>UDPv4</type>
         <interfaceWhiteList>
           <address><laptop-wired-ip></address>
           <address>127.0.0.1</address>
         </interfaceWhiteList>
       </transport_descriptor>
     </transport_descriptors>
     <participant profile_name="participant_profile" is_default_profile="true">
       <rtps>
         <useBuiltinTransports>false</useBuiltinTransports>
         <userTransports>
           <transport_id>udp_wired</transport_id>
         </userTransports>
       </rtps>
     </participant>
   </profiles>
   ```
3. In each new terminal: `export FASTRTPS_DEFAULT_PROFILES_FILE=<path of the file>` (with the lab's domain, and
   `RMW_IMPLEMENTATION` unset, or the file is not read).
4. Check it works, with the lab's mocap running: `ros2 topic hz /poses` shows about 120 Hz. Nothing (or `no new messages`)
   means the wrong address in the file, the wrong domain, or the lab's server is off. If the laptop gets a new address
   (a new network lease), edit the file first, then open new terminals.

**At the slot:**

1. Environment, in a **new terminal** for each terminal of the slot, never one used for the sim (Humble here; on Juan's
   laptop Jazzy, see [`docs/jazzy-checklist.md`](docs/jazzy-checklist.md); the commands in order are in
   [`docs/lab-commands.md`](docs/lab-commands.md), step 1): `source src/krazy8/scripts/env.sh`, then join the lab's
   graph as the handout says: `ROS_LOCALHOST_ONLY` **and** `ROS_AUTOMATIC_DISCOVERY_RANGE` unset (or the laptop will
   not see the lab's network), the lab's domain, and `FASTRTPS_DEFAULT_PROFILES_FILE` pointing at the lab's Fast DDS
   profile file (kept outside the repo). The profile holds the laptop's own IP: check it against `ip -4 addr` in every
   new terminal and fix the file first if it changed. For sim runs only, in other terminals: `ROS_LOCALHOST_ONLY=1` on
   Humble, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on Jazzy (where `ROS_LOCALHOST_ONLY` is deprecated), and no
   profile variable.
2. The lab must be running its Crazyswarm2 server, the mocap and the drones (its own preflight). **The launch arms each
   level's drones before its takeoff** (`arm:=true`, or `arm: true` in the lab config's `commander.yaml`): the commander
   calls `/cfN/arm` for the level's drones, waits for every answer (`arm_timeout` 2 s) and `arm_settle` (1 s: the server
   answers once the request is sent, not once the drone is armed), then takes off. It never disarms: the firmware
   disarms about 5 s after landing, so every level arms again. No arm service, no answer or a failed call refuses the
   takeoff with the reason (the mission ends `ABORTED`, nobody in the air). The manual arm call, as a fallback, is in
   [`docs/lab-commands.md`](docs/lab-commands.md) step 2. `arm` is off by default (`commander.yaml`, and the sim,
   which has no arm service).
3. Check the inputs before takeoff:
   ```bash
   ros2 topic hz /poses                          # about 100-120 Hz
   ros2 topic echo --once /krazy8/window         # the window, where it really is (our relay's topic)
   ros2 service list | grep -E "cf[0-9]+/(arm|takeoff|land|notify_setpoints_stop)"   # one of each per drone
   ros2 topic info -v /cf3/cmd_full_state        # only the lab's subscriber: we are the only publisher
   ```
   The window comes only from the lab's own `/poses`: since 7 Dec there is no `/vrpn_mocap/*` topic, and we do not depend
   on another group's node. `real.launch.py` starts `window_relay` (`krazy8_bringup`), which republishes the body
   `Ventana1` of `/poses` (`window_body` in `common.yaml`) as a `PoseStamped` on `/krazy8/window` (`window_topic`), the
   topic every node of ours reads. Its warnings (in the launch output, node `window_relay`): "the window body 'Ventana1'
   is not in /poses; bodies seen: [...]" = the mocap runs but has no body with that name (fix `window_body` or the rigid
   body's name; it repeats only if the list of names changes); "no message on /poses" = the mocap stream is down or not
   reaching this laptop (check the domain and the profile file). The window must not be missing at takeoff: the planner
   refuses a window older than `window_max_age`.
   The drones must be on their pads and still: each drone's origin is its own pose on the pad (steady for 1 s).
4. Launch (the drones the lab gave us, in order; a level N flies the first N), then click the goal in RViz. **Every
   attempt is logged** in `~/Documents/robotica_avanzada/lab-logs/`, outside the repo: the launch output through
   `tee`, and a bag with `/rosout` started before it (the exact lines: [`docs/lab-commands.md`](docs/lab-commands.md)
   steps 4 and 5):
   ```bash
   ros2 launch krazy8_bringup real.launch.py drones:=cf2,cf5 levels:=1,2 goal:=rviz arm:=true \
       lab:=$PWD/src/krazy8/krazy8_bringup/config/lab 2>&1 | tee -i ~/Documents/robotica_avanzada/lab-logs/<date>-<try>.log
   ```
   RViz opens, the drones stay on the floor and the mission waits in `WAIT_GOAL` (the log says `IDLE -> WAIT_GOAL`;
   RViz shows `WAIT_GOAL, level 1` and `click 2D Goal Pose` above the room). Pick **2D Goal Pose** in RViz's toolbar and click the goal on the
   floor (the arrow's direction is ignored; the goal's height is `goal_height`, 1.0 m, in `goal_click.yaml`): the click
   starts the level. Click inside the green rectangle on the floor (the room minus `room_margin`; for a level of 2 or 3
   drones also inside the inner one, which leaves room for the formation). A goal the planner refuses is logged with
   the reason (`mission: refused: ...`), nobody takes off and the mission waits for another click. A click at any other
   time (planning, flying) is ignored with a log line. `goal:=rviz` needs RViz (`rviz:=true`, the default).
   Without `goal:=rviz`: `goal:=x,y,z` starts `goal_node`, which publishes a fixed goal on `goal_topic` and the level
   starts at once (the lab has no goal topic; if course staff name one, put it in the lab's `common.yaml` and start
   without `goal:=`). `lab:=` defaults to the installed `lab.example`; `lab:=none` applies no overlay.
5. In the log, before the first takeoff, the planner prints the window it read and `start / home: ...` (each drone's pad
   pose and where it will return and land). Check them against reality. If something is missing the mission refuses
   (`no pose yet on ...`, `no steady origin yet ...`, `no takeoff service yet ...`, `takeoff refused, no arm service`
   or `no arm answer`) and ends `ABORTED` without moving.
6. Between levels the mission waits in `BETWEEN` with the drones on the floor (`/krazy8/mission_status`). Move the
   window if needed, then click the next level's goal with 2D Goal Pose (`goal:=rviz`), or give the go with the last
   goal:
   ```bash
   ros2 service call /krazy8/next_level std_srvs/srv/Trigger
   ```
7. **Stopping.** After the last level the mission is `DONE`: Ctrl-C ends the launch. **Ctrl-C does not land anything:**
   it only stops our nodes. A drone in the air then gets no setpoints: the firmware levels out after 0.5 s and cuts the
   motors after 2 s (the handout also says the lab's daemon lands on a gap). So never Ctrl-C while a drone flies if
   it can be avoided; to end a level early use the manual landing (step 8) first.
8. **Emergency.** Our safety node lands every flying drone by itself and shows the reason (wall hit, out of the room,
   no pose for 0.2 s, two drones closer than 0.15 m...). To land everything by hand while our nodes run, publish a
   safety event (the commander lands every flying drone, the mission ends `ABORTED`):
   ```bash
   ros2 topic pub --once -w 1 --keep-alive 2 /krazy8/safety_event krazy8_msgs/msg/SafetyEvent "{trigger: manual, text: 'manual landing'}" --qos-reliability reliable --qos-durability transient_local
   ```
   If our nodes are dead or hung, the teacher uses the lab's own landing or its emergency stop (cuts the motors);
   whoever holds the emergency stop keeps it in reach during the whole flight. Ctrl-C of our launch is not an emergency
   stop. The raw `notify_setpoints_stop` then `land` service calls are a last resort only: **between them the motors are
   off and the drone falls** (1.00 m to 0.67 m in the sim with a 0.8 s gap). Details and the exact calls:
   [`docs/lab-commands.md`](docs/lab-commands.md) step 8.

## Lab dry run without drones

With no Crazyswarm2 server, `real.launch.py` plans from the mocap and refuses to take off cleanly. Replay the real
window bag and launch our nodes on wall time (no `--clock`):

```bash
export ROS_DOMAIN_ID=52 ROS_LOCALHOST_ONLY=1   # Jazzy: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST instead
ros2 bag play <bag> --topics /poses   # the window is its body Ventana1; the relay makes /krazy8/window
ros2 launch krazy8_bringup real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0 rviz:=false
```

## Packages

| Package | What it is |
| --- | --- |
| [`krazy8_core`](krazy8_core) | Pure Python (numpy, no ROS): builds the mission plan and checks it against every rule. Plot tools. |
| [`krazy8_msgs`](krazy8_msgs) | Interfaces: the `Trajectory` plan message, the `Plan` service, the `SetMode` and `Follow` actions, the `Setpoints`, `FollowerStatus`, `CommanderState` and `SafetyEvent` messages. |
| [`krazy8_control`](krazy8_control) | Flight nodes: planner, follower, commander, mission, safety and world view. |
| [`krazy8_sim`](krazy8_sim) | Sim-only nodes: the scenario (window and goal as poses), the mocap publisher (TF to the lab's `/poses`, a `NamedPoseArray`) and the requirements checker. |
| [`krazy8_bringup`](krazy8_bringup) | Launch files, the configs the nodes run with, and the goal nodes (`goal_node`: a fixed goal; `goal_click_node`: the goal clicked in RViz). |

## Development

One formatter for every `.py` file: [ruff](https://docs.astral.sh/ruff/) (`ruff format`, line length 120, settings in
[`pyproject.toml`](pyproject.toml)). It is a dev tool, not a runtime dependency: install it in the workspace venv
(`source scripts/env.sh`, then `python -m pip install ruff`). From `src/krazy8`:

```bash
python -m ruff format .          # format everything
python -m ruff format --check .  # only check (exit 1 if a file would change)
```

Format before every commit, and keep a formatting change in a commit of its own.

## Configuration

- The values live in [`krazy8_bringup/config/`](krazy8_bringup/config): `common.yaml` (drone names and topic names),
  `planner.yaml` (every number the planner uses), `scenarios/` (window pose, start positions and goal), `lab.example/` (values that differ in the lab), one file per other node
  (`checker.yaml`, `commander.yaml`, `follower.yaml`, `goal_click.yaml`, `mission.yaml`, `safety.yaml`, `sim_pose.yaml`, `world_view.yaml`), `sim/server.yaml` (the sim server) and
  `rviz/krazy8.rviz`.
- Every value of the mission is a parameter: room, heights, wall, window, formation, speeds, hold time. Nothing is
  hard-coded in the nodes.
- Pick the levels with `levels:=1,2,3` and the scenario with `scenario:=moving|cross|same_side` (a file name in
  `config/scenarios/`; add your own there; a scenario lists one window per level).
- The patch for Crazyswarm2's sim (`patches/crazyswarm2-sim.patch`) fixes its hover offset (Mellinger mass from
  `sim.mellinger_mass` in `server.yaml`), makes its mode switching and landing like the real firmware's, and stops
  the quiet-shutdown traceback.
- [`krazy8_core/config/example.yaml`](krazy8_core/config/example.yaml) holds the same values as `planner.yaml`, as a
  fixture for the core's tests and plot tools: change both together.

## Layout

What exists today. **Reading the chart:** a box is a node, a rounded shape is a topic. An arrow *into* a topic is a
publisher, an arrow *out of* it is a subscriber; a dashed arrow is a service or action call (caller to server). Nodes with
a dashed border run only in the sim; in the lab the lab's own mocap and Crazyswarm2 server take their place. `rviz2` is
the 14th executable the launch files start (the 13 others are drawn). The mission is the top-level state machine and
never talks to the drones; the commander is the only node that does, and it forwards the follower's setpoints only while
the drones are STREAMING; the safety node only reads, apart from the backup landing when the commander is gone. Each node
is described in [`docs/nodes.md`](docs/nodes.md).

```mermaid
flowchart LR
    classDef sim stroke-dasharray: 5 3
    classDef topic fill:#eef,stroke:#669

    SC[scenario_node]:::sim
    SP[sim_pose_node]:::sim
    SRV["crazyflie_server (sim) / lab's Crazyswarm2 server"]:::sim
    CHK[requirements_checker]:::sim
    MC[lab mocap]
    WR[window_relay]
    GN["goal_node (lab) / goal_click_node (goal:=rviz)"]
    P[planner_node]
    M[mission_node]
    F[follower_node]
    CMD[commander_node]
    SAF[safety_node]
    WV[world_view_node]
    RV[rviz2]

    T_POSES(["/poses (NamedPoseArray)"]):::topic
    T_SIMWIN(["/krazy8/sim_window"]):::topic
    T_WIN(["/krazy8/window"]):::topic
    T_GOAL(["/goal/pose"]):::topic
    T_CLICK(["/goal_pose"]):::topic
    T_PLAN(["/krazy8/plan"]):::topic
    T_SP(["/krazy8/setpoints"]):::topic
    T_FS(["/krazy8/follower_status"]):::topic
    T_CS(["/krazy8/commander_state"]):::topic
    T_MS(["/krazy8/mission_status"]):::topic
    T_HB(["/krazy8/mission_heartbeat"]):::topic
    T_SE(["/krazy8/safety_event"]):::topic
    T_MK(["/krazy8/world_markers"]):::topic
    T_TF(["/tf"]):::topic
    T_CF(["/cfN/cmd_full_state"]):::topic

    SRV --> T_TF --> SP
    SC --> T_SIMWIN --> SP
    SP --> T_POSES
    MC --> T_POSES
    T_POSES --> WR & P & M & F & CMD & SAF & WV & CHK
    WR --> T_WIN
    T_WIN --> P & SAF & WV & CHK
    SC --> T_GOAL
    GN --> T_GOAL
    T_GOAL --> P & WV & CHK
    RV --> T_CLICK --> GN
    P --> T_PLAN
    T_PLAN --> F & WV & CHK
    F --> T_SP
    T_SP --> CMD & SAF
    F --> T_FS
    T_FS --> M & CHK
    CMD --> T_CS
    T_CS --> M & SAF & WV & CHK
    M --> T_MS
    T_MS --> SC & GN & WV & CHK
    M --> T_HB --> CMD
    SAF --> T_SE
    T_SE --> CMD & CHK
    WV --> T_MK --> RV
    CMD --> T_CF --> SRV

    M -.->|"service make_plan"| P
    M -.->|"action set_mode"| CMD
    M -.->|"action follow"| F
    GN -.->|"service next_level"| M
    CMD -.->|"services /cfN/arm, takeoff, land, notify_setpoints_stop"| SRV
    SAF -.->|"services /cfN/land, notify_setpoints_stop (commander lost)"| SRV
```

With `plan.launch.py` (planner only) the scenario also publishes `/poses` itself, with the drones parked.
