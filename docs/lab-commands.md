# Lab slot: commands in order (Jazzy laptop)

Longer version of the README's "Fly it in the lab". Every other command (sim, tests, watching a run):
[`commands.md`](commands.md). Workspace: `~/Documents/robotica_avanzada/crazyflie_ws`. Flights only with a teacher.
The lab's network details (domain, addresses, the Fast DDS profile file) are given by the lab and are never in this repo; the README says how to make the profile.

## Once, before the slot (no lab needed)

```bash
cd ~/Documents/robotica_avanzada/crazyflie_ws
cp -r src/krazy8/krazy8_bringup/config/lab.example src/krazy8/krazy8_bringup/config/lab   # git-ignored; already made on this laptop
cp -n src/krazy8/krazy8_bringup/config/lab.example/commander.yaml src/krazy8/krazy8_bringup/config/lab/   # arm: true, if an older copy lacks it
mkdir -p ~/Documents/robotica_avanzada/lab-logs   # every launch log and bag goes here, outside the repo
```

The Fast DDS profile file (made as in the [README](../README.md#fly-it-in-the-lab); it holds this laptop's own IP) lives
outside the repo, never in `src/`. Its path is used in step 1.

Edit `src/krazy8/krazy8_bringup/config/lab/`; every value has a comment. Fill in at the lab:
- `planner.yaml`: `window_radius` (0.2286 is the number we were given, not measured by us) and `window_normal_axis` (x).
- `common.yaml`: `drone_names` (the drones the lab gives us, in order; or pass `drones:=` at launch).
- the goal: clicked in RViz at the slot (`goal:=rviz`, steps 5 and 6); its height is `goal_height` 1.0 m
  (`config/goal_click.yaml`; to change it, a `goal_click.yaml` with a `goal_click_node` section in `config/lab/`).
  Level-3 goals must be within 1.76 m of the centre in x and y (RViz draws the box).

## At the slot

1. **Fresh terminals only**, for every terminal of the slot (launch, bag, checks, manual landing): open a new one, never
   one used for the sim. A sim terminal may still have `ROS_LOCALHOST_ONLY` or `ROS_AUTOMATIC_DISCOVERY_RANGE` set
   (then the laptop does not see the lab's network), and a lab terminal must not be reused for the sim later (the
   profile variable would stay set). In each new terminal, before any `ros2` command:
   ```bash
   cd ~/Documents/robotica_avanzada/crazyflie_ws
   unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
   source src/krazy8/scripts/env.sh
   export ROS_DOMAIN_ID=<the lab's domain>
   export FASTRTPS_DEFAULT_PROFILES_FILE=<your profile file, its full path>
   ip -4 addr                                            # this laptop's IP on the lab's network now
   grep -n "address" "$FASTRTPS_DEFAULT_PROFILES_FILE"   # the IP the profile holds: must be the same
   ros2 daemon stop                                      # a daemon started with other settings would answer for them
   ```
   **Compare the two IPs by eye.** If they differ (a new network lease), fix the IP in the profile file first, then
   open the terminals again. `RMW_IMPLEMENTATION` must be unset (Fast DDS, the default) or the profile is not read.
2. **The lab runs** its Crazyswarm2 server, the mocap and the drones. Drones on their pads, still. Nobody arms them by
   hand: **the launch arms each level's drones before its takeoff** (`arm:=true`, also `arm: true` in the lab config's
   `commander.yaml`; the firmware disarms about 5 s after each landing, so every level arms again). If a drone cannot
   be armed (no arm service, no answer within `arm_timeout` 2 s, a failed call) the takeoff is refused and the mission
   ends `ABORTED` with the reason, nobody in the air. Fallback, by hand, only if the launch cannot arm (a drone, every
   field):
   ```bash
   ros2 service call /cf2/arm crazyflie_interfaces/srv/Arm "{arm: true}"
   ```
   then launch with `arm:=false`. The firmware disarms again about 5 s after each landing: arm again before each level.
   **An unarmed takeoff** shows in the lab server's log (from a recorded lab session) as `takeoff refused by the
   firmware: EBUSY (16), the supervisor does not allow flight (not armed, ...)`: the drone stays on the floor and our
   takeoff ends `timeout` after `takeoff_timeout` 20 s (our commander does not see that refusal). Arm and try again.
3. **Check the inputs** (all four must look right before launching):
   ```bash
   ros2 topic hz /poses                                  # about 100-120 Hz
   ros2 topic echo --once /krazy8/window                 # the window, where it really is (needs window_relay: see below)
   ros2 service list | grep -E "cf[0-9]+/(arm|takeoff|land|notify_setpoints_stop)"   # one of each per drone
   ros2 topic info -v /cf3/cmd_full_state                # only the lab's subscriber; we are the only publisher
   ```
   `/krazy8/window` is made by our `window_relay` from the body `Ventana1` of `/poses`; the launch of step 5 starts it. To
   check the window before launching, run it alone in a spare terminal (opened as in step 1), then Ctrl-C it:
   ```bash
   ros2 run krazy8_bringup window_relay --ros-args --params-file src/krazy8/krazy8_bringup/config/common.yaml
   ```
   Its warnings: `the window body 'Ventana1' is not in /poses; bodies seen: [...]` = the mocap runs but has no body
   with that name (fix `window_body`, or ask the lab); `no message on /poses` = no mocap stream here (domain, profile
   file). **In your own `config/lab/common.yaml`, `window_topic` must be `/krazy8/window`** (delete the line, or set it to
   that): the window comes from our own relay, not from a node of the lab.
4. **Record** (its own terminal, opened as in step 1; start it before the launch, Ctrl-C it after `DONE`). `<date>-<try>`
   names each attempt, for example `2026-12-15-try1`:
   ```bash
   ros2 bag record -o ~/Documents/robotica_avanzada/lab-logs/<date>-<try>-bag -e "/rosout|/poses|/goal/pose|/krazy8/.*|/cf[0-9]+/cmd_full_state"
   ```
   The bag keeps `/rosout` (every node's log, ours and the lab's server), the mocap, the goal, all our topics and
   what we streamed. It is outside the repo; bags never go in git.
5. **Launch** (level N flies the first N drones listed; RViz opens), its output saved with `tee`:
   ```bash
   ros2 launch krazy8_bringup real.launch.py drones:=cf2,cf5 levels:=1 goal:=rviz arm:=true \
       lab:=$PWD/src/krazy8/krazy8_bringup/config/lab 2>&1 | tee -i ~/Documents/robotica_avanzada/lab-logs/<date>-<try>.log
   ```
   (`tee -i` keeps writing through Ctrl-C, so the shutdown lines are saved too.) The first line says `arm True`.
   **Wait for `WAIT_GOAL`**: the log says `mission: IDLE -> WAIT_GOAL`, RViz shows `WAIT_GOAL, level 1` above
   the room. Nothing takes off yet.
6. **Click the goal:** in RViz pick **2D Goal Pose** (toolbar) and click on the floor inside the green rectangle (for 2
   or 3 drones, inside the inner one); the arrow's direction does not matter. The click starts the level. **Read the
   log before the takeoff:** the window the planner read and `start / home: ...` per drone; then `arming [...]`,
   `armed [...]` (about 1 s, `arm_settle`) and the takeoff. A refused goal logs
   `mission: refused: <reason>` and goes back to `WAIT_GOAL` without moving: click again. A click while a level plans
   or flies is ignored (`click ... ignored`). (Without RViz: `goal:=x,y,z` and `rviz:=false`, as before: the level
   starts at once, and `no pose yet`, `no steady origin yet` or `no takeoff service yet` end it `ABORTED` without
   moving.)
7. **Between levels** (`BETWEEN`, drones on the floor): move the window, then click the next goal with 2D Goal Pose
   (or keep the last goal with `ros2 service call /krazy8/next_level std_srvs/srv/Trigger`); `levels:=1,2,3` runs all
   three.
8. **End:** after `DONE`, Ctrl-C the launch, then the bag. **Ctrl-C does not land anything:** never use it while a drone
   flies. Check that both files are there: `ls -l ~/Documents/robotica_avanzada/lab-logs/`.
9. **Emergency:** our safety node lands by itself. To land everything by hand while our nodes run, publish a safety
   event (in a terminal opened as in step 1):
   ```bash
   ros2 topic pub --once -w 1 --keep-alive 2 /krazy8/safety_event krazy8_msgs/msg/SafetyEvent "{trigger: manual, text: 'manual landing'}" --qos-reliability reliable --qos-durability transient_local
   ```
   Our commander stops streaming and lands every flying drone (notify, then land, in milliseconds); every drone goes
   `EMERGENCY` and the mission ends `ABORTED`. The command exits after 2 s and leaves nothing behind for a later launch.
   If our nodes are dead or hung, the teacher uses **the lab's own landing or emergency stop**. Keep the lab's
   emergency stop in reach the whole flight. Last resort only, the two raw calls, in this order (`height`: the drone's
   home z from the log's `start / home` line; 0.06 here is an example):
   ```bash
   ros2 service call /cfN/notify_setpoints_stop crazyflie_interfaces/srv/NotifySetpointsStop "{group_mask: 0, remain_valid_millisecs: 100}"
   ros2 service call /cfN/land crazyflie_interfaces/srv/Land "{group_mask: 0, height: 0.06, duration: {sec: 2, nanosec: 0}}"
   ```
   **Between the two calls the motors are off and the drone falls** (in the sim a 0.8 s gap dropped one from 1.00 m to
   0.67 m). While our nodes run they do nothing: our 50 Hz stream cancels the land. All commands:
   [`commands.md`](commands.md).

## Known failures

- `takeoff failed: timeout`: look in `/rosout` for the lab server's `EBUSY ... not armed` or `arm(1) refused by the
  firmware`. Check the drone's battery, locked and tumbled flags first (`ros2 topic echo --once --field data
  /display/vehicle/cf1/status/can_be_armed`, also `is_locked`, `is_tumbled`, `battery`). Our commander logs `armed` even
  when the firmware refused.
- `setpoints_lost`: the follower's 50 Hz stream stalled (gaps up to 0.56 s, caused by its multi-threaded executor). The
  fix (a single-threaded follower) is merged but was not tried on real drones; the lab flights set
  `setpoint_timeout: 0.6` in `config/lab/commander.yaml` (the template does not) instead of the default 0.3, as a stopgap.
- `refused: room` or `wall`: the goal or the window pose does not fit the room; click the goal inside the area.
- `the window body 'Ventana1' is not in /poses`: set `window_body` in `config/lab/common.yaml`.
- No `/poses`: a network problem (domain, profile, interface) or the lab's server is off.

## What was checked

Build, tests, the sim mission and the lab launch without drones (`real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0
rviz:=false lab:=<config/lab>`: nodes start, goal logged, mission in `IDLE`, Ctrl-C clean). `goal:=rviz`: checked in
the sim on Humble (wait, refused click, click ignored in flight, click in `BETWEEN`), with the click sent as RViz's
message. Flown in the lab on 14 Dec 2026: levels 1, 2 and 3 reached `DONE`, with `setpoint_timeout` 0.6 s (the default
is 0.3 s).
