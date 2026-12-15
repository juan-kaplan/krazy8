# Nodes

One section per node (and per launch file): what it reads and publishes, its states and its parameters. The values of
the parameters live in [`krazy8_bringup/config/`](../krazy8_bringup/config). All times are in node time (the sim's
`/clock` in the sim); the nodes whose timers run on `/clock` wait for it. The pure-Python library the nodes use is in
[`core.md`](core.md).

Conventions used below: "best effort" and "reliable" are QoS reliability; "transient local" is a latched topic.
`poses_topic` is the lab's mocap stream, `NamedPoseArray` (best effort) with a body per drone named like it.

## Who talks to whom

The complete list of connections, one row per node, as the code creates them (`create_publisher`, `create_subscription`,
`create_client`, `create_service`, `ActionClient`, `ActionServer`). The pictures in [`diagrams/`](diagrams) draw the
same thing in pieces. `poses` is `/poses`, `window` is `/krazy8/window`, `goal` is `/goal/pose` (the `poses_topic`,
`window_topic` and `goal_topic` parameters of `common.yaml`); `K` stands for `/krazy8/`.

| Node (executable) | Publishes | Subscribes | Calls (client) | Serves |
|---|---|---|---|---|
| `mission_node` | `K mission_status`, `K mission_heartbeat` | `poses`, `K commander_state`, `K follower_status` | service `K make_plan`; actions `K set_mode`, `K follow` | service `K next_level` |
| `planner_node` | `K plan` | `poses`, `window`, `goal` | | service `K make_plan` |
| `follower_node` | `K setpoints`, `K follower_status` | `poses`, `K plan` | | action `K follow` |
| `commander_node` | `/<cf>/cmd_full_state`, `K commander_state` | `poses`, `K setpoints`, `K safety_event`, `K mission_heartbeat` | services `/<cf>/takeoff`, `land`, `notify_setpoints_stop`, `arm` (with `arm`) | action `K set_mode` |
| `safety_node` | `K safety_event` | `poses`, `window`, `K setpoints`, `K commander_state` | services `/<cf>/land`, `notify_setpoints_stop` (only if the commander is gone) | |
| `world_view_node` | `K world_markers` | `poses`, `window`, `goal`, `K plan`, `K commander_state`, `K mission_status` | | |
| `window_relay` | `window` | `poses` | | |
| `goal_node` (lab) | `goal` | | | |
| `goal_click_node` (`goal:=rviz`) | `goal` | `/goal_pose` (RViz), `K mission_status` | service `K next_level` | |
| `rviz2` | `/goal_pose` (2D Goal Pose tool) | `K world_markers`, `/tf` | | |
| `scenario_node` (sim) | `K sim_window`, `goal` (and `poses`, `window` with `plan.launch.py`) | `K mission_status` | | |
| `sim_pose_node` (sim) | `poses` | `K sim_window`, `/tf` | | |
| `requirements_checker` (sim) | | `poses`, `window`, `goal`, `K mission_status`, `K safety_event`, `K commander_state`, `K plan`, `K follower_status` | | |
| `crazyflie_server` (sim, from `crazyflie_sim`) | `/tf` | `/<cf>/cmd_full_state` | | services `/<cf>/takeoff`, `land`, `notify_setpoints_stop`, `arm` |

In the lab the lab's own mocap publishes `/poses` and Crazyswarm2's server takes the place of `crazyflie_server`; neither
is ours. [`diagrams/list_edges.py`](diagrams/list_edges.py) prints the calls found in the code, to check this table.

## commander (`krazy8_control/commander_node.py`)

The only node that talks to the drones. It keeps each drone's mode and takes off, streams to and lands them on
Crazyswarm2's per-drone services and topics. Modes: IDLE, HIGH_LEVEL, STREAMING, EMERGENCY. The action runs in its own
thread (this node uses a multi-threaded executor) and a timer checks it.

**Action `/krazy8/set_mode` (`krazy8_msgs/SetMode`)** for the goal's `drone_names` (the others keep their mode and are
never commanded):

- TAKEOFF: only if those drones are IDLE and each has an origin, its own steady pose on the floor taken before the first
  takeoff. With `arm` it first arms them (`/<name>/arm`), refuses the takeoff if a service is missing, an answer does not
  come within `arm_timeout` or a call fails, then waits `arm_settle`. Then: takeoff to origin + `takeoff_height`, done
  when each has been within `takeoff_tolerance` of its hover point for `settle_time`. The drones are never disarmed: the
  firmware disarms by itself after landing.
- STREAM: only if those drones are HIGH_LEVEL, setpoints for them arrived within `setpoint_timeout` and each first
  position is within `takeoff_tolerance` of its drone. Done at once.
- LAND: to origin z + `land_height`; done when each has been at z <= origin z + `land_height` + `landed_margin` for
  `landed_time`. The drones go IDLE.

**Topics in**

- `/krazy8/setpoints` (`krazy8_msgs/Setpoints`): while STREAMING each one is forwarded to `/<name>/cmd_full_state`
  (`crazyflie_interfaces/FullState`). No setpoint for `setpoint_timeout` lands the flying drones and switches every drone
  to EMERGENCY (reason `setpoints_lost`). Leaving STREAMING (LAND or EMERGENCY): stop forwarding, then
  `notify_setpoints_stop`, then land when it answers (or after `notify_wait` s).
- `/krazy8/safety_event` (`krazy8_msgs/SafetyEvent`, reliable, transient local): while flying (HIGH_LEVEL or STREAMING)
  or taking off (a TAKEOFF goal running, also while it arms), an event lands the flying drones and switches every drone
  to EMERGENCY (reason `safety: <text>`). A takeoff still arming then calls no takeoff. An event that arrives otherwise
  (for example the latched one after a restart) is logged and ignored.
- `/krazy8/mission_heartbeat` (`std_msgs/Empty`): while flying, no heartbeat for `mission_timeout` lands the flying drones
  and switches every drone to EMERGENCY (reason `mission_lost`), which lasts until this node restarts.
- `poses_topic`.

**Topic out:** `/krazy8/commander_state` (`krazy8_msgs/CommanderState`, reliable, transient local): on every change and
every 1 / `state_rate` s.

**Services called:** `/<name>/takeoff`, `/<name>/land` and `/<name>/notify_setpoints_stop` (`crazyflie_interfaces`), and
with `arm` `/<name>/arm`.

**Parameters:** `arm` (bool), `arm_timeout`, `arm_settle`, `drone_names`, `poses_topic`, `origin_window` (s),
`origin_max_motion`, `origin_max_height` (m: the origin is the mean of the last `origin_window` s of poses if they stayed
within `origin_max_motion` and below `origin_max_height`), `takeoff_height`, `takeoff_duration`, `takeoff_tolerance`,
`settle_time`, `takeoff_timeout`, `land_height`, `land_duration`, `landed_margin`, `landed_time`, `land_timeout`,
`state_rate`, `mission_timeout`, `setpoint_timeout`, `remain_valid_millisecs` (of the notify service), `notify_wait`.

## mission (`krazy8_control/mission_node.py`)

The top-level state machine. It never talks to the drones: it asks the planner for a plan, the commander for modes and
the follower for flights. It flies the `levels` in a row; level N flies the first N drones of `drone_names` (the others
stay on the floor, never asked for anything).

**States:** IDLE (waiting for the clock, the poses, the planner, the commander and the follower) -> PLANNING
(`make_plan` with empty starts, only to check the plan: a refused plan is ABORTED and nobody takes off) -> TAKEOFF ->
REPLAN (`make_plan` again from the measured hover points, so the first setpoint is where the drones are; refused:
ABORTED) -> STREAM (wait for the follower to be READY with the new plan, then ask the commander for STREAM) -> OUTBOUND
-> HOLD -> RETURN (one Follow goal each) -> LAND -> BETWEEN (the drones are on the floor and the window may move; the
next level starts after `next_level_wait` s, or, whatever the wait, when someone calls `/krazy8/next_level`) -> PLANNING
of the next level, and DONE after the last one. The plan of each level is made when the level starts, with the window
where it is then.

ABORTED when an action fails or the commander reports EMERGENCY (the next level never starts); after a failure in the air
it asks for a landing. ABORTED and DONE are final: the answer of a request that was still out then (the goal an
emergency cut short) is ignored.

**With `wait_for_goal`** (`goal:=rviz`, someone clicks the goal in RViz): IDLE, once ready, goes to WAIT_GOAL instead of
PLANNING; `/krazy8/next_level` starts the level there as in BETWEEN; BETWEEN never starts the next level by itself
(`next_level_wait` is not used); a refused PLANNING goes back to WAIT_GOAL (the reasons are logged, nobody took off). A
refused REPLAN is ABORTED as always.

**Topics out:** `/krazy8/mission_status` (`krazy8_msgs/MissionStatus`, reliable, transient local): on every state change,
with the level (in BETWEEN and WAIT_GOAL the next one) and its drones. `/krazy8/mission_heartbeat` (`std_msgs/Empty`):
every 1 / `heartbeat_rate` s, the whole time.

**Service served:** `/krazy8/next_level` (`std_srvs/Trigger`): in BETWEEN (and WAIT_GOAL) it starts the next level,
otherwise it is refused.

**Topics in:** `poses_topic` (the latest position of each drone is kept), `/krazy8/commander_state`,
`/krazy8/follower_status`.

**Called:** service `/krazy8/make_plan` (`krazy8_msgs/Plan`); actions `/krazy8/set_mode` (`SetMode`) and
`/krazy8/follow` (`Follow`).

**Parameters:** `drone_names`, `poses_topic`, `levels` (the levels to fly, in order, each the number of drones),
`next_level_wait` (s in BETWEEN before the next level starts by itself; 0: wait for the service), `heartbeat_rate` (Hz),
`tick_rate` (Hz, the state machine), `ready_timeout` (s, how long STREAM waits for the follower), `wait_for_goal`
(default false; `real.launch.py` sets it with `goal:=rviz`).

## planner (`krazy8_control/planner_node.py`)

Builds and checks the whole mission plan when asked, and publishes it only if every rule holds.

**Inputs** (`header.frame_id` ignored, the latest of each is kept): the window pose T_v and the goal
(`geometry_msgs/PoseStamped`; the window best effort, the goal both volatile and transient local, so a publisher that
sends it once also matches) and the drones' poses on `poses_topic`.

A drone has two points ([`origin.py`](../krazy8_control/krazy8_control/origin.py)), both its own steady pose on the floor
(the mean of `origin_window` s in which it moved less than `origin_max_motion`, below `origin_max_height`; there is no
origin topic): **home**, the first of the launch (the plan returns to it and lands there), and **start**, the latest (the
plan starts above it). A start farther than `home_max_offset` (m, horizontal) from home refuses the plan. Both are logged
at each plan.

**Service `/krazy8/make_plan` (`krazy8_msgs/Plan`):** plans for the request's `drone_names` (each one of ours; the origins
and the order of the plan). `ok=true` plus the `plan_id` when the plan passed; `ok=false` plus one line per reason
otherwise (nothing is published then): an unknown drone, a missing pose, a window pose that arrived more than
`window_max_age` ago (the window may move between levels, so a stale one is never used) or a rule that fails. The window
centre and rotation of each plan are logged.

**Topic out:** `/krazy8/plan` (`krazy8_msgs/Trajectory`, reliable, transient local): the last accepted plan.

**Parameters:** every field of `krazy8_core.params.Params`; `drone_names` (every drone the planner knows);
`window_topic`; `window_max_age` (s, node time); `home_max_offset`; `goal_topic`; `poses_topic`; `origin_window`,
`origin_max_motion`, `origin_max_height`.

## follower (`krazy8_control/follower_node.py`)

Streams the plan to the commander as full-state setpoints and flies it one segment at a time. The node runs on a single
threaded executor and the action is `async`: it awaits, so the one executor thread keeps running the stream timer, which
moves the goal on. (The multi-threaded executor made the 50 Hz timer late in lab try 9: stalls up to 0.56 s.)

**Topic in `/krazy8/plan`** (`krazy8_msgs/Trajectory`, reliable, transient local): the plan to fly. It is accepted when its
`drone_names` are some of ours and its labels hold one run of `hold_label`; the plan then rests at its first sample and
the drones of the plan are the ones followed and streamed (the others are ignored). Also `poses_topic`.

**Topic out `/krazy8/setpoints`** (`krazy8_msgs/Setpoints`): every 1 / `stream_rate` s the whole time it has a plan: the
reference at plan time tau. Between Follow goals tau does not move and the velocity and acceleration are zero, so the
drones are held at rest at the end of the last segment (the plan is at rest there).

**Topic out `/krazy8/follower_status`** (`krazy8_msgs/FollowerStatus`, reliable, transient local): on a new plan and every
1 / `status_rate` s.

**Action `/krazy8/follow`** (`krazy8_msgs/Follow`, feedback every 1 / `status_rate` s): OUTBOUND (up to the first hold
sample), HOLD (the hold samples) and RETURN (the rest), asked in that order for the plan it holds. A goal moves tau from
the segment's first sample to its last at the clock rate s, and succeeds when every drone has been within
`arrive_tolerance` of the last sample for `arrive_time`. It fails after the segment's nominal duration +
`arrive_timeout`, or if the plan changes.

**Clock:** one tau for all drones. A drone's lag is tau minus the plan time of the sample nearest to its measured
position, searched `search_window` s around tau. s falls from 1 at `lag_start` to `min_rate` at `lag_full` (the largest
lag), changes by at most `rate_slew` per second, and the streamed velocity and acceleration are scaled to match
([`follow.py`](../krazy8_control/krazy8_control/follow.py)).

**Parameters:** `drone_names`, `poses_topic`, `frame_id` (of the setpoints), `hold_label`, `stream_rate`, `status_rate`
(Hz), `search_window`, `lag_start`, `lag_full`, `arrive_time`, `arrive_timeout` (s), `min_rate`, `rate_slew` (1/s),
`arrive_tolerance` (m).

## safety (`krazy8_control/safety_node.py`)

Watches every flight and asks for an emergency landing when something goes wrong. It only reads; the commander lands the
drones, except when the commander itself is gone (below). The maths of each trigger is in
[`safety.py`](../krazy8_control/krazy8_control/safety.py): no ROS, one function per trigger. Each takes arrays (one row
per drone) and returns `None` when it is quiet, or (indices of the drones involved, worst value, limit) when it fires.
Lengths in m, angles in rad, times in s.

Only the drones the commander has in HIGH_LEVEL or STREAMING are checked (the ones in a level; the parked ones may sit
outside the mocap view): separation is between flying drones only, `pose_lost` only for flying drones.

**Topics in:** `poses_topic` (`NamedPoseArray`) and `window_topic` (`PoseStamped`), both best effort, `/krazy8/setpoints`
(`krazy8_msgs/Setpoints`), `/krazy8/commander_state` (`krazy8_msgs/CommanderState`, reliable, transient local).

**Topic out `/krazy8/safety_event`** (`krazy8_msgs/SafetyEvent`, reliable, transient local): the first trigger that fires,
once per flight; the commander lands every drone. Triggers, each with a `check_*` flag: `wall` (a drone's body touches
the wall), `room` (a drone's centre outside the room), `pose_lost` (no pose from a drone for `pose_timeout`),
`separation` (two drones closer than `min_separation`), `tracking` (a drone farther than `max_tracking_error` from its
latest setpoint, only while STREAMING) and `tilt` (a drone tilted more than `max_tilt`). Armed only while a drone is
HIGH_LEVEL or STREAMING.

**Commander lost:** no commander state for `commander_timeout` while the last one had a drone flying. As a last resort,
once, this node calls `/<name>/land` (`land_height`, `land_duration`) on every drone and, if they were streaming,
`/<name>/notify_setpoints_stop` (`remain_valid_millisecs`): the commander's order. Without it a hovering drone would
never land and a streaming one would fall when the firmware cuts the motors.

**Services called:** `/<name>/land` and `/<name>/notify_setpoints_stop` (`crazyflie_interfaces`).

**Parameters:** `drone_names`, `poses_topic`, `window_topic`, `room_min`, `room_max`, `wall_thickness`, `window_radius`,
`drone_radius`, `window_normal_axis`, `min_normal_horizontal` (the planner's values), `check_rate`, `check_wall`,
`check_room`, `check_pose_lost`, `check_separation`, `check_tracking`, `check_tilt`, `wall_margin`, `room_margin`,
`pose_timeout`, `min_separation`, `max_tracking_error`, `max_tilt`, `tilt_debounce` (s over `max_tilt` before it fires),
`commander_timeout`, `origin_window`, `origin_max_motion`, `origin_max_height` (the origin of a drone, as the commander
takes it: where it lands), `land_height`, `land_duration`, `remain_valid_millisecs`, `notify_wait` (the commander's).

## world view (`krazy8_control/world_view_node.py`)

Draws the room, the wall with its window, the plan and the drones as RViz markers. It reads only the shared topics, so it
works the same in the sim and in the lab.

**Inputs:** `window_topic` (`PoseStamped`) and `poses_topic` (`NamedPoseArray`), both best effort, the latest of each is
kept; `/krazy8/plan` (`krazy8_msgs/Trajectory`, reliable, transient local); `/krazy8/commander_state` (`CommanderState`,
reliable, transient local): while any drone is EMERGENCY the reason is shown as a big text above the room; `goal_topic`
(`PoseStamped`, reliable, volatile and transient local, like the planner): the goal as a sphere;
`/krazy8/mission_status` (`MissionStatus`, reliable, transient local): the state and level as a text above the room
("click 2D Goal Pose" in WAIT_GOAL). On the floor, where a goal may go (x, y): the room minus `room_margin`, and for a
level of 2 or 3 drones (the mission's level) the smaller box that leaves room for its formation (`krazy8_core` formation
slots); the planner has the last word.

**Topic out:** `/krazy8/world_markers` (`visualization_msgs/MarkerArray`), every 1 / `publish_rate` s. The wall is drawn
across the room's projection on the wall plane (not clipped to the room when the wall is rotated).

**Parameters:** `drone_names`, `poses_topic`, `window_topic`, `room_min`, `room_max`, `wall_thickness`, `window_radius`,
`drone_radius`, `window_normal_axis`, `min_normal_horizontal`, `room_margin`, `formation_side`, `formation_yaw` (the
planner's values), `goal_topic`, `frame_id`, `publish_rate`, `room_color`, `wall_color`, `window_color` (r, g, b, a),
`emergency_color` (r, g, b, a), `emergency_text_position`, `emergency_text_height` (m), `emergency_text_width`
(characters per line), `wall_segments`, `line_width`, `plan_labels`, `plan_colors` (r, g, b per label), `drone_colors`
(r, g, b per drone), `drone_alpha`, `goal_color`, `goal_size` (m, sphere diameter), `area_color` (r, g, b, a),
`status_color`, `status_text_position`, `status_text_height` (m).

## pose input (`krazy8_control/pose_input.py`)

The drones' poses as the lab's mocap gives them: one `NamedPoseArray` topic (`/poses`, best effort) with a body per
drone, named like the drone. Every wanted body becomes a `PoseStamped` for `callback(name, msg)`.

## origin (`krazy8_control/origin.py`)

ORIGEN of each drone, taken from its own pose on the floor (the lab has no origin topic; a parked drone's pose is steady
to 0.1 mm). Two points per drone: `home`, the first steady pose of the launch (every return and landing go there), and
`start`, the latest steady pose on the floor (the pad a drone takes off from; a landing a few cm off moves it). No ROS.

## follow (`krazy8_control/follow.py`)

The follower's maths, with no ROS: where the plan's segments are, how far behind the plan a drone is, how the shared
clock slows down for it, and what to stream when the clock is not at its nominal rate.

## window relay (`krazy8_bringup/window_relay.py`, lab and sim)

Takes the window from the lab's own mocap stream, so no other group's node is needed. It subscribes to `poses_topic`
(`NamedPoseArray`, best effort), picks the body named `window_body` and republishes its pose as a `PoseStamped` on
`window_topic` (best effort; header frame `frame_id`, stamp of the mocap message). Every node that needs the window reads
`window_topic`.

Diagnosis (the node's main use at the lab), checked every `check_period` s:

- `window_body` missing from `/poses` for more than `missing_timeout` s: one warning with the body names it does see,
  again only when those names change; an info line when the body is back.
- `/poses` itself silent for more than `poses_timeout` s (or never seen since the start): one warning, an info line when
  it is back.

**Parameters:** `poses_topic`, `window_topic`, `window_body`, `frame_id`, `missing_timeout` (s), `poses_timeout` (s),
`check_period` (s).

## goal node (`krazy8_bringup/goal_node.py`, lab)

Publishes a fixed OBJETIVO as a `PoseStamped` on `goal_topic`, as the sim's scenario does (reliable, transient local,
world frame, orientation identity). The lab has no goal topic (B7), so `real.launch.py` starts this when a goal is given;
if course staff name a topic, remap `goal_topic` instead and do not start it.

**Parameters:** `goal_topic`, `goal` (x, y, z in m), `frame_id`, `publish_rate` (Hz: the planner keeps the latest one; the
latch alone would do, the repeats also reach a late volatile subscriber).

## goal click node (`krazy8_bringup/goal_click_node.py`, `goal:=rviz`)

RViz's 2D Goal Pose sets OBJETIVO and starts the level. `real.launch.py` starts it instead of `goal_node` and sets the
mission's `wait_for_goal`.

A click (`geometry_msgs/PoseStamped` on `click_topic`, RViz's `/goal_pose`) counts only while the mission waits for a goal
(WAIT_GOAL before a level, or BETWEEN): the goal (x, y of the click, z = `goal_height`, orientation identity: the arrow's
direction is ignored) goes out on `goal_topic` (reliable, transient local, like `goal_node`), then `/krazy8/next_level` is
called. At any other time the click is ignored with a log line, so the goal of a level that is planning or flying never
changes (the planner plans twice per level from its latest goal).

**Topic in:** `/krazy8/mission_status` (`krazy8_msgs/MissionStatus`, reliable, transient local).

**Parameters:** `goal_topic`, `click_topic`, `goal_height` (m), `frame_id`.

## scenario (`krazy8_sim/scenario_node.py`, sim only)

Publishes the window pose and the goal, as the lab will (the lab has no origin topic: a drone's origin is its own pose on
the floor). The window moves between levels: it is the window of the level in the latest `/krazy8/mission_status` (level
1 before the first status), so it changes while the drones are on the floor, never during a level.

**Topics out** (`geometry_msgs/PoseStamped`, every 1 / `publish_rate` s; `header.frame_id` left empty, the frame is the
world frame): `window_topic` (reliable, volatile, like the lab's mocap body), `goal_topic` (reliable, transient local: a
goal is given once). With `publish_poses` (planner-only launch, no sim server) it also parks the drones: `poses_topic`
(`NamedPoseArray`, best effort), one body per drone at `start_positions`.

**Topic in:** `/krazy8/mission_status` (`krazy8_msgs/MissionStatus`, reliable, transient local).

**Parameters:** `drone_names`, `window_topic`, `goal_topic`, `publish_rate` (Hz), `window_centers` (flat: x, y, z of the
window of each level; a level past the last one uses the last), `window_quats` (flat: x, y, z, w of each level),
`start_positions` (flat: x, y, z where each drone is placed, in the order of `drone_names`; the launch files put the sim
drones there; more drones than `drone_names` are ignored), `goal` (x, y, z), `publish_poses`, `poses_topic`.

## sim pose (`krazy8_sim/sim_pose_node.py`, sim only)

The sim server publishes TF only; this turns it into the lab's mocap topic: one `NamedPoseArray` with a body per drone,
named like it, plus the window as the body `window_body` (the lab's `Ventana1`), taken from `sim_window_topic`
(`PoseStamped`, the scenario's window; `window_relay` then makes `window_topic` from `/poses`, as in the lab).

**Topic out:** `poses_topic` (`NamedPoseArray`, best effort, volatile, every 1 / `pose_rate` s; `frame_id` `poses_frame`).
**TF in:** `world_frame` -> each drone name.

**Parameters:** `drone_names`, `poses_topic`, `poses_frame`, `world_frame`, `pose_rate` (Hz), `window_body`,
`sim_window_topic`.

## requirements checker (`krazy8_sim/requirements_checker.py`, sim only)

Watches one whole run and, when the mission reaches DONE or ABORTED, checks what the drones actually flew against the
assignment ([`requirements.py`](../krazy8_sim/krazy8_sim/requirements.py), see [`core.md`](core.md)), prints a table per
level, writes a CSV and exits 0 if every rule passed in every level, 1 otherwise (also 1 on Ctrl-C before the end: the
run was not finished).

**Topics in:** `poses_topic` (`NamedPoseArray`, best effort), `window_topic` (`PoseStamped`, best effort), `goal_topic`
(`PoseStamped`, reliable, volatile and transient local), `/krazy8/mission_status`, `/krazy8/safety_event`,
`/krazy8/commander_state`, `/krazy8/plan` and `/krazy8/follower_status` (reliable, transient local).

The window and goal of a level are the latest ones when its plan was accepted (TAKEOFF); ORIGEN is each drone's home as
the planner takes it ([`origin.py`](../krazy8_control/krazy8_control/origin.py)); with `goal:=rviz` a PLANNING refused
back to WAIT_GOAL (nobody took off) is no level; the formation phases are the plan's labels at the follower's progress.
Times are node time: start it with `use_sim_time` when the sim publishes `/clock`, and before the drones take off (the
homes are the first steady poses).

**Parameters:** every field of `krazy8_sim.requirements.Limits`, `drone_names`, `poses_topic`, `window_topic`,
`goal_topic`, `origin_window`, `origin_max_motion`, `origin_max_height`, `hold_label`, `finish_delay` (s after DONE or
ABORTED, for late events), `out_dir` (the CSV goes here; `~` is expanded).

## Launch files (`krazy8_bringup/launch/`)

**`real.launch.py`**: our nodes only, for the lab (and for the sim, which includes this file): planner, follower,
commander, mission, safety, world view, RViz and, when a goal is given, `goal_node` (or, with `goal:=rviz`,
`goal_click_node`). No sim server, no scenario, no mocap publisher. Arguments:

- `levels:=1,2,3`: the levels to fly, in order; level N flies the first N drones.
- `drones:=cf2,cf5`: the drones that fly, in order; default: `drone_names` of the config.
- `lab:=<folder>|none`: overlays of the config files: a file there named like one in `config/` (`planner.yaml`,
  `common.yaml`...) is applied after it; default: the installed `lab.example`; `none`: no overlay.
- `goal:=x,y,z`: starts `goal_node` (or set `goal` in the lab's `goal.yaml`). `goal:=rviz`: the mission waits in WAIT_GOAL
  and a click on RViz's 2D Goal Pose sets the goal and starts the level (`goal_click_node`, `goal_click.yaml`; needs
  `rviz:=true`).
- `relay:=true|false`: default true, `window_relay` makes `window_topic` from the `window_body` of `/poses`; false only to
  point `window_topic` at another source for a test.
- `arm:=true|false`: the commander arms each takeoff's drones first; default: `arm` of the config, false in
  `commander.yaml`, true in `lab.example`.
- `rviz:=true|false`, `use_sim_time:=false`.

**`sim.launch.py`**: the whole sim flight: Crazyswarm2's sim server, the scenario and the mocap pose publisher, plus our
nodes, which `real.launch.py` starts (the same ones the lab runs, on the sim's clock, with no lab overlay and the
scenario's goal). Every drone of `common.yaml` exists; the mission flies the levels in a row, level N with the first N
drones. Arguments:

- `levels:=1,2,3`: the levels to fly, in order; a single one such as `2` flies just that.
- `scenario:=moving|cross|same_side`: `moving`: the window moves between levels.
- `rviz:=true|false`.
- `check:=true|false`: default true, start the requirements checker (`krazy8_sim.requirements_checker`) with the sim.
- `goal:=rviz`: the scenario's goal is not used: the mission waits for a click on RViz's 2D Goal Pose, as
  `real.launch.py goal:=rviz`; the scenario's window and starts stay.

With the checker, the launch ends by itself when the mission is DONE or ABORTED and the checker has printed its table:
the last line of `ros2 launch` is `REQUIREMENTS: PASS` or `REQUIREMENTS: FAIL` with the checker's exit code (0 only if
every rule passed in every level; 1 also if the launch was stopped before the end). The launch's own exit code stays 0.

**`plan.launch.py`**: planner-only run: the scenario (window, goal and, here, the mocap poses of the parked drones) and
the planner for the first `level` drones; no drone flies. Ask for plans by hand (README, Quick start). Arguments:
`level:=1|2|3`, `scenario:=cross|same_side|moving`.
