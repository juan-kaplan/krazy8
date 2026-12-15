<p align="center">
  <img src="docs/krazy-8.webp" width="250" alt="Krazy-8, the character, in a nod to the project name">
  <br>
  <sub>Krazy-8</sub>
</p>

# Krazy-8

One to three [Crazyflie](https://www.bitcraze.io/products/crazyflie-2-1/) drones fly a round trip in formation,
crossing a virtual wall through a window. ROS 2 (Humble and Jazzy), Python, a planner that checks every sample of the
plan, a follower that streams it, and a safety node that lands everything when a rule is broken.

<p align="center">
  <img src="docs/sim-top.webp" width="49%" alt="Level 3 in the simulator, seen from above: three drones cross the window in the wall">
  <img src="docs/sim-side.webp" width="49%" alt="The same flight seen from the side">
</p>

<sub>Level 3 (three drones) in the simulator, in RViz: top view and side view of the same run, sped up 4x (the simulator
runs at about 0.27x real time here, so this is close to real time).</sub>

Start here: [set it up](#set-up-from-scratch), [try it in the simulator](#try-it-in-the-simulator),
[fly it in the lab](#fly-it-in-the-lab), [how it works](#how-it-works).

## What it does

The mission, for 1, 2 or 3 drones: take off to 0.50 m above the start, fly to a goal, hover for 2 s, fly back to 0.50 m
above the start and land on it. If the goal is on the other side of a virtual wall, the only way across is a round
window in it. With 2 or 3 drones they fly in formation, except for takeoff, landing and the window crossing.

The planner builds the whole plan offline and checks every sample of it against the rules (room, height, wall and
window, formation, separation, downwash). A plan that breaks a rule is rejected with a readable reason and nothing is
published. The [table below](#how-it-meets-the-assignment) lists each requirement and where it is enforced and checked.

## Status

| Where | State |
| --- | --- |
| Simulator | Levels 1, 2 and 3 fly to `DONE` and the requirements checker prints `REQUIREMENTS: PASS` (about 7 minutes for the whole activity on a 12-core desktop). |
| Lab, 14 Dec 2026 | Levels 1, 2 and 3 each flew to `DONE` with real Crazyflies (12 tries in the slot; several early tries ended on the setpoint watchdog, see the limits). Our nodes only: the lab ran Crazyswarm2 and the mocap. |
| Ubuntu 22.04, ROS 2 Humble | Developed and tested here: 156 tests pass. |
| Ubuntu 24.04, ROS 2 Jazzy | Built and flown in the simulator on 12 Dec (`REQUIREMENTS: PASS`). On that run one timing-sensitive test failed (`test_planner_origins.py`, a wait that is too short, not a planner error). Not re-run since. |

**Known limits**

- **Ctrl-C lands nothing.** It only stops our nodes; a drone in the air then gets no setpoints and the firmware cuts the
  motors after 2 s. To end a flight early, use the [manual landing](#fly-it-in-the-lab).
- **`window_radius` 0.2286 m in the lab config is not measured.** It is the number we were given for the lab's window.
  The default in `planner.yaml` is a guess (0.30 m). Wall, window and clearance values in the planner are guesses until
  measured.
- **The commander logs `armed` when the firmware refuses to arm.** It trusts the answer of the arm service. A drone that
  was not armed then fails the takeoff by timeout (`takeoff_timeout`, 20 s), with nobody in the air.
- **The lab flights used `setpoint_timeout` 0.6 s, not the default 0.3 s.** The follower's setpoint stream stalled; the
  fix (a single-threaded follower, merged) was tested in the simulator only, not on real drones yet.
- The requirements checker and the sim measure the simulator, not the real drones. The lab is checked by the flights.

## How it meets the assignment

The assignment is course material and is not in this repo. Each row says what we do about one requirement.

| Requirement | How it is met | Where it is checked |
| --- | --- | --- |
| Takeoff from the origin to 0.50 m above it | Each drone's origin is its own steady pose on the pad. It takes off to the origin plus `takeoff_height` (0.52 m: the hover sags below the target, so 2 cm above `min_height`). | Commander waits for the hover point; checker `way_back` |
| Fly to the goal | The planner builds minimum-jerk legs to the goal; the follower streams them at 50 Hz. | Checker `hold` (reached the goal) |
| Hover 2 s at the goal | `hold_time` (2.0 s) in the plan. | Checker `hold` |
| Return to 0.50 m above the origin, then land on it | The plan goes back to each drone's home; the commander lands at the origin's height. | Checker `way_back`, `landing` |
| Minimum height 0.50 m | Planner rule `min_height` (outside takeoff and landing). | Planner `min_height`; checker `min_height` |
| Room 4 x 4 x 2 m | Every planned position stays `room_margin` inside the room; the safety node lands on leaving it. | Planner `room`; safety `room`; checker `room` |
| Wall and window | The crossing goes through the window along its axis; clearance `wall_clearance` from the wall plane everywhere else. Window pose comes from the mocap as a `PoseStamped`; the wall normal is one axis of its rotation (`window_normal_axis`, a parameter). | Planner `wall`; safety `wall` (lands if a body touches the wall); checker `wall` |
| Formation 0.25 to 0.30 m (levels 2 and 3) | Offsets are a pair or an equilateral triangle, `formation_side` 0.275 m. | Planner `formation_band`; checker `formation` |
| No formation in takeoff, landing and the crossing | The drones leave the formation for a line through the window; the band is checked only while the plan is labelled `formation` or `hold`. | Planner and checker, by label |
| No drone directly below another | All slots are at the same height; a drone more than `downwash_dz` lower within `downwash_radius` horizontally is a violation. | Planner `downwash`; checker `downwash` |
| Emergency landing: wall, outside the room, no pose for 0.2 s, drones closer than 0.15 m | The safety node's triggers `wall`, `room`, `pose_lost`, `separation`. The commander lands every flying drone and the reason is shown in RViz and logged. | Safety node; checker `safety_event` |
| More safety mechanisms | Triggers `tracking` (far from the setpoint) and `tilt`; the mission heartbeat; the setpoint watchdog; a backup landing if the commander dies. | Safety node, commander |
| One to three drones | `levels:=1,2,3`: level N flies the first N drones. | Checker, per level |
| Trajectory generator, follower, safety | Planner node, follower node, safety node (see [how it works](#how-it-works)). | Unit tests, simulator |
| Every value is a parameter | Every number is in a YAML file in [`krazy8_bringup/config/`](krazy8_bringup/config). | |
| Simulation that validates the requirements | `sim.launch.py` runs the whole mission in Crazyswarm2's simulator and the checker measures the flown poses. | `REQUIREMENTS: PASS` |

## Set up from scratch

Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop`), or Ubuntu 24.04 with Jazzy. You also need `git`, `colcon`,
`vcstool`, [`uv`](https://docs.astral.sh/uv/) and the usual build tools (`build-essential`, `cmake`). We use `~/krazy8_ws`
as the workspace; any folder works. Every command is run from the workspace root unless it says otherwise.

**1. Clone and get the dependencies** (Crazyswarm2, motion capture tracking and the Crazyflie firmware, pinned in
`deps.repos`). The import clones the firmware's submodules; it took 2 minutes on a fast connection:

```bash
mkdir -p ~/krazy8_ws/src/deps && cd ~/krazy8_ws/src
git clone https://github.com/juan-kaplan/krazy8.git
cd ~/krazy8_ws
vcs import --recursive src/deps < src/krazy8/deps.repos
```

If the firmware's CMSIS submodule fails to clone (`curl 56`), retry inside `src/deps/crazyflie-firmware`:

```bash
git -c http.version=HTTP/1.1 submodule update --init --depth 1 vendor/CMSIS
```

**2. Python environment, simulator patch and firmware bindings.** The simulator needs `rowan`, a recent `setuptools` and
`transforms3d` (the system's copies are too old for numpy 1.26) and the firmware's Python bindings. The venv has system
site packages so that it sees ROS:

```bash
uv venv --python /usr/bin/python3 --system-site-packages .venv
uv pip install --python .venv/bin/python -r src/krazy8/requirements.txt swig "setuptools>=64" "transforms3d>=0.4.2"
src/krazy8/scripts/apply_sim_patch.sh
touch src/deps/crazyflie-firmware/COLCON_IGNORE
(source .venv/bin/activate && export PYTHONNOUSERSITE=1 && cd src/deps/crazyflie-firmware && make cf2_defconfig && make bindings_python)
```

The patch fixes the simulator's hover offset, makes its mode switching and landing like the real firmware's, and stops a
traceback at shutdown (details in [`patches/crazyswarm2-sim.patch`](patches/crazyswarm2-sim.patch)). The script says
`applied` (or `already applied`).

**3. Build.** In a fresh shell, `scripts/env.sh` loads the one ROS in `/opt/ros`, the venv, the firmware bindings and
`install/` (once it exists). It does not set `ROS_DOMAIN_ID`:

```bash
source src/krazy8/scripts/env.sh
python -m colcon build --packages-up-to krazy8_bringup crazyflie crazyflie_sim
source src/krazy8/scripts/env.sh
```

It ends with `Summary: 11 packages finished`.

**4. Run the tests** (about 10 s; the tests that start a node need the sourced environment and the built packages):

```bash
cd src/krazy8
PYTHONNOUSERSITE=1 python3 -m pytest -q krazy8_core krazy8_control krazy8_bringup krazy8_sim
cd ../..
```

It ends with `156 passed`. [`docs/tests.md`](docs/tests.md) says what the longer tests cover.

On Jazzy the steps are the same; the results of our run are in [`docs/jazzy-checklist.md`](docs/jazzy-checklist.md).

## Try it in the simulator

Use a domain of your own for every terminal of the run and keep the run on this computer (Humble:
`ROS_LOCALHOST_ONLY=1`; Jazzy: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` instead):

```bash
source src/krazy8/scripts/env.sh
export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1
```

**One level, no window on screen** (about 2 minutes). The mission goes `IDLE` through `TAKEOFF`, `OUTBOUND`, `HOLD`,
`RETURN` and `LAND` to `DONE`, and the last line is `REQUIREMENTS: PASS`:

```bash
ros2 launch krazy8_bringup sim.launch.py levels:=1 scenario:=cross rviz:=false
```

**The whole activity** (levels 1, 2 and 3 in a row, the window moving between levels, RViz open, about 7 minutes):

```bash
ros2 launch krazy8_bringup sim.launch.py
```

RViz shows the room, the wall with its window, the plan and the drones; a safety stop shows as red text above the room.
At the very end `crazyflie_server` may print `rcl_shutdown already called` and "process has died": a shutdown race of the
simulator, after the verdict.

**The requirements check.** `sim.launch.py` starts the checker. It judges the poses the drones really flew, not the
plan, prints a PASS/FAIL table per level and shuts the launch down. The last line is `REQUIREMENTS: PASS` or
`REQUIREMENTS: FAIL`. It also writes a CSV to `~/.ros/krazy8_checks/`. The rules are listed in
[`docs/core.md`](docs/core.md#requirements-krazy8_simrequirementspy); every limit is in
[`checker.yaml`](krazy8_bringup/config/checker.yaml). `check:=false` leaves it out.

**A goal clicked in RViz,** as in the lab. The mission waits in `WAIT_GOAL` with the drones on the floor. Pick **2D Goal
Pose** in RViz's toolbar and click inside the green rectangle on the floor; the click starts the level:

```bash
ros2 launch krazy8_bringup sim.launch.py levels:=1 goal:=rviz
```

Other options: `levels:=2` or `levels:=1,3`; `scenario:=moving` (default, the window moves between levels), `cross`
(one window) or `same_side` (no crossing). Every command with what it prints (watching a run, forcing a safety stop,
plans without flying, plots): [`docs/commands.md`](docs/commands.md).

## Fly it in the lab

Flights only in assigned slots with a teacher. The lab runs Crazyswarm2 and the mocap; we run **our nodes only**
(`real.launch.py`) on our own computer, on the lab's ROS graph. Our nodes read the mocap's `/poses` (`NamedPoseArray`),
take each drone's origin from its pose on the pad and the window from the body `Ventana1` (`window_relay` republishes it
as `/krazy8/window`); the goal is clicked in RViz. The full slot, step by step: [`docs/lab-commands.md`](docs/lab-commands.md).

**Before the slot (once).** Copy the lab config template. `config/lab/` is git-ignored, so it is the place for anything
private; each file overlays the config file of the same name (drones and topics, window radius and normal axis,
`arm: true`, a manual go between levels). Every value has a comment with its source.

```bash
cp -r src/krazy8/krazy8_bringup/config/lab.example src/krazy8/krazy8_bringup/config/lab
```

**The Fast DDS profile.** The mocap is only reachable through the laptop's wired adapter, and Fast DDS also tries every
other interface, so the profile limits DDS to the wired adapter plus loopback and finds the lab's computers by unicast.
Keep the file **outside the repo**: it holds this computer's own IP and the lab's. Make it once per network lease:

1. Find the wired adapter's address with `ip -4 addr` (the adapter on the lab's cable; the `inet` address without the
   `/prefix`). Call it `<laptop-wired-ip>`. The lab gives you the addresses of its own computers that run the ROS 2
   side; call them `<lab-peer-ip>`.
2. Write the file, replacing the placeholders (one `<locator>` per lab address):
   ```xml
   <?xml version="1.0" encoding="UTF-8" ?>
   <profiles xmlns="http://www.eprosima.com">
     <transport_descriptors>
       <transport_descriptor>
         <transport_id>udp_wired</transport_id>
         <type>UDPv4</type>
         <maxInitialPeersRange>16</maxInitialPeersRange>
         <interfaceWhiteList>
           <address><laptop-wired-ip></address>
           <address>127.0.0.1</address>
         </interfaceWhiteList>
       </transport_descriptor>
     </transport_descriptors>
     <participant profile_name="participant_profile" is_default_profile="true">
       <rtps>
         <userTransports>
           <transport_id>udp_wired</transport_id>
         </userTransports>
         <useBuiltinTransports>false</useBuiltinTransports>
         <builtin>
           <initialPeersList>
             <locator><udpv4><address><lab-peer-ip></address></udpv4></locator>
           </initialPeersList>
         </builtin>
       </rtps>
     </participant>
   </profiles>
   ```
3. In every new terminal: `export FASTRTPS_DEFAULT_PROFILES_FILE=<path of the file>`, the lab's domain, and
   `RMW_IMPLEMENTATION` unset (or the file is not read).
4. With the lab's mocap running, `ros2 topic hz /poses` shows about 120 Hz. Nothing means the wrong address, the wrong
   domain or the lab's server is off. If the laptop gets a new address, edit the file first, then open new terminals.
   `useBuiltinTransports` must be `false`: otherwise Fast DDS also opens its built-in transports (shared memory and UDP on
   every interface) next to ours, and the whitelist does not hold.

**At the slot, in short.** Use new terminals (never ones used for the sim) with `ROS_LOCALHOST_ONLY` and
`ROS_AUTOMATIC_DISCOVERY_RANGE` unset, the lab's domain and the profile. Check the inputs, then launch and click the goal:

```bash
ros2 topic hz /poses                 # about 100-120 Hz
ros2 topic echo --once /krazy8/window
```

```bash
ros2 launch krazy8_bringup real.launch.py drones:=cf2,cf5 levels:=1 goal:=rviz arm:=true \
    lab:=$PWD/src/krazy8/krazy8_bringup/config/lab
```

RViz opens and the mission waits in `WAIT_GOAL`. Click the goal with **2D Goal Pose**; the log shows the window the
planner read and each drone's `start / home` before the takeoff, so check them against reality. The launch arms each
level's drones before its takeoff (`arm:=true`); if a drone cannot be armed the takeoff is refused and nobody leaves the
floor. After `DONE`, Ctrl-C the launch (never while a drone flies).

**Emergency.** The safety node lands every flying drone by itself. To land everything by hand while our nodes run,
publish a safety event; the commander lands every flying drone and the mission ends `ABORTED`:

```bash
ros2 topic pub --once -w 1 --keep-alive 2 /krazy8/safety_event krazy8_msgs/msg/SafetyEvent "{trigger: manual, text: 'manual landing'}" --qos-reliability reliable --qos-durability transient_local
```

If our nodes are dead, the teacher uses the lab's own landing or emergency stop and keeps it in reach during the whole
flight.

## How it works

Krazy-8 is one controller that runs against one of two environments: the lab (real Crazyflies, the mocap and
Crazyswarm2's server) or the simulator (a simulated server, a scenario that gives the window and the goal, and a
requirements checker). The controller's nodes are the same in both; only what is on the other side of `/poses` and
`/cfN/...` changes. In the pictures a box is a node and an oval is a topic: an arrow into an oval is a publisher, an
arrow out of it is a subscriber. A dashed arrow is a service or an action (caller to server). Green is the lab, orange
the simulator.

**Overview.** The controller on the left, the lab and the simulator on the right.

![Overview: the controller on the left, the lab and the simulator on the right](docs/diagrams/overview.svg)

**Inputs.** Where `/poses`, the window and the goal come from.

![Inputs](docs/diagrams/inputs.svg)

**One level.** How the mission, planner, follower and commander fly a level, and which actions, services and topics
they use. The mission is the top-level state machine and never talks to the drones; the commander is the only node that
does.

![One level](docs/diagrams/level.svg)

**Safety.** What the safety node watches and what it can do.

![Safety](docs/diagrams/safety.svg)

**Simulator.** The parts that only exist in the simulator.

![Simulator](docs/diagrams/sim.svg)

The complete list of connections, node by node, is the table in [`docs/nodes.md`](docs/nodes.md#who-talks-to-whom), and
each node is described there with its parameters. The pure-Python library (the plan, the geometry, the rule checks) is in
[`docs/core.md`](docs/core.md). The diagrams are Graphviz sources in [`docs/diagrams/`](docs/diagrams); regenerate the
SVGs with `docs/diagrams/render.sh` (needs `graphviz`).

| Package | What it is |
| --- | --- |
| [`krazy8_core`](krazy8_core) | Pure Python (numpy, no ROS): builds the mission plan and checks it against every rule. Plot tools. |
| [`krazy8_msgs`](krazy8_msgs) | Interfaces: the `Trajectory` plan message, the `Plan` service, the `SetMode` and `Follow` actions, the `Setpoints`, `FollowerStatus`, `CommanderState` and `SafetyEvent` messages. |
| [`krazy8_control`](krazy8_control) | Flight nodes: planner, follower, commander, mission, safety and world view. |
| [`krazy8_sim`](krazy8_sim) | Simulator-only nodes: the scenario (window and goal as poses), the mocap publisher (TF to the lab's `/poses`) and the requirements checker. |
| [`krazy8_bringup`](krazy8_bringup) | Launch files, the configs the nodes run with, `window_relay` and the goal nodes. |

## Safety

The safety node watches every flight (it is armed while a drone is in `HIGH_LEVEL` or `STREAMING`). The first trigger
that fires publishes one latched `/krazy8/safety_event` (the trigger, the drones, the value, the limit and a text); the
commander then stops streaming, lands every drone and goes to `EMERGENCY` with the reason. The reason is logged as an
error and shown in RViz as red text above the room. There is no replanning in flight, and the motors-off `emergency`
service is never used. The mission learns about it from the commander's state and goes `ABORTED`.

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

Three more mechanisms live in the commander: no setpoint for `setpoint_timeout` lands the drones (`setpoints_lost`), no
mission heartbeat for `mission_timeout` lands them (`mission_lost`), and an arm that fails refuses the takeoff.

If the commander itself dies, nothing would land the drones (a hovering one stays up; a streaming one falls when the
firmware cuts the motors after 2 s without setpoints). So when `/krazy8/commander_state` is silent for
`commander_timeout` (1 s) while the last state had a drone flying, the safety node calls `/<name>/land` and, after
streaming, `/<name>/notify_setpoints_stop` on every drone itself, once. It is the one case where the commander is not
the only node that talks to the drones.

## Configuration, tests and development

- The values live in [`krazy8_bringup/config/`](krazy8_bringup/config): `common.yaml` (drone and topic names),
  `planner.yaml` (every number the planner uses), `scenarios/` (window pose, start positions and goal per scenario;
  add your own there, one window per level), `lab.example/` (the values that differ in the lab), one file per other node
  and `rviz/krazy8.rviz`. Every value of the mission is a parameter; nothing is hard-coded in the nodes.
- [`krazy8_core/config/example.yaml`](krazy8_core/config/example.yaml) holds the same values as `planner.yaml`, as a
  fixture for the core's tests and plot tools: change both together.
- Tests: step 4 of the setup (156 tests). The core alone (plan and rule checks, no ROS) is
  `PYTHONPATH=src/krazy8/krazy8_core python3 -m pytest -q src/krazy8/krazy8_core`.
- Formatting: [ruff](https://docs.astral.sh/ruff/) (`ruff format`, line length 120, settings in
  [`pyproject.toml`](pyproject.toml)). It is a dev tool: `python -m pip install ruff` in the workspace venv. From
  `src/krazy8`, `python -m ruff format --check .` only checks; format before every commit and keep a formatting change
  in a commit of its own.
