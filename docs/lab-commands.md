# Lab slot: commands in order (Jazzy laptop)

Short version of the README's "Flying in the lab". Every other command (sim, tests, watching a run):
[`commands.md`](commands.md). Workspace: `~/Documents/robotica_avanzada/crazyflie_ws`. Flights only with a teacher.
The lab's network details (domain, addresses) are in the lab handout and never in this repo.

## Once, before the slot (no lab needed)

```bash
cd ~/Documents/robotica_avanzada/crazyflie_ws
cp -r src/krazy8/krazy8_bringup/config/lab.example src/krazy8/krazy8_bringup/config/lab   # git-ignored; already made on this laptop
```

Edit `src/krazy8/krazy8_bringup/config/lab/`; every value has a comment. Fill in at the lab:
- `planner.yaml`: `window_radius` (0.2286 is another group's number, not measured) and `window_normal_axis` (x).
- `common.yaml`: `drone_names` (the drones the lab gives us, in order; or pass `drones:=` at launch).
- the goal: clicked in RViz at the slot (`goal:=rviz`, step 4); its height is `goal_height` 1.0 m
  (`config/goal_click.yaml`; to change it, a `goal_click.yaml` with a `goal_click_node` section in `config/lab/`).
  Level-3 goals must be within 1.76 m of the centre in x and y (RViz draws the box).

## At the slot

1. **Fresh terminal.** Neither discovery variable may be set (the laptop must see the lab's network), then the lab's domain:
   ```bash
   cd ~/Documents/robotica_avanzada/crazyflie_ws
   unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
   source src/krazy8/scripts/env.sh && source install/setup.bash
   export ROS_DOMAIN_ID=<the lab's, from the handout>
   ```
2. **The lab runs** its Crazyswarm2 server, the mocap and the drones. Drones on their pads, still. We never call `arm`.
3. **Check the inputs** (all four must look right before launching):
   ```bash
   ros2 topic hz /poses                                  # about 100-120 Hz
   ros2 topic echo --once /vrpn_mocap/ventana1/pose      # the window, where it really is
   ros2 service list | grep -E "cf[0-9]+/(takeoff|land|notify_setpoints_stop)"   # one of each per drone
   ros2 topic info -v /cf3/cmd_full_state                # only the lab's subscriber; we are the only publisher
   ```
4. **Launch** (level N flies the first N drones listed; RViz opens):
   ```bash
   ros2 launch krazy8_bringup real.launch.py drones:=cf2,cf5 levels:=1 goal:=rviz \
       lab:=$PWD/src/krazy8/krazy8_bringup/config/lab
   ```
   **Wait for `WAIT_GOAL`**: the log says `mission: IDLE -> WAIT_GOAL`, RViz shows `WAIT_GOAL, level 1` above
   the room. Nothing takes off yet.
5. **Click the goal:** in RViz pick **2D Goal Pose** (toolbar) and click on the floor inside the green rectangle (for 2
   or 3 drones, inside the inner one); the arrow's direction does not matter. The click starts the level. **Read the
   log before the takeoff:** the window the planner read and `start / home: ...` per drone. A refused goal logs
   `mission: refused: <reason>` and goes back to `WAIT_GOAL` without moving: click again. A click while a level plans
   or flies is ignored (`click ... ignored`). (Without RViz: `goal:=x,y,z` and `rviz:=false`, as before: the level
   starts at once, and `no pose yet`, `no steady origin yet` or `no takeoff service yet` end it `ABORTED` without
   moving.)
6. **Between levels** (`BETWEEN`, drones on the floor): move the window, then click the next goal with 2D Goal Pose
   (or keep the last goal with `ros2 service call /krazy8/next_level std_srvs/srv/Trigger`); `levels:=1,2,3` runs all
   three.
7. **End:** after `DONE`, Ctrl-C. **Ctrl-C does not land anything:** never use it while a drone flies.
8. **Emergency:** our safety node lands by itself. To land everything by hand while our nodes run, publish a safety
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

## Checked on this laptop (no lab)

Build, tests, the sim mission and the lab launch without drones (`real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0
rviz:=false lab:=<config/lab>`: nodes start, goal logged, mission in `IDLE`, Ctrl-C clean). `goal:=rviz` (B13): checked in
the sim on Humble only (wait, refused click, click ignored in flight, click in `BETWEEN`), with the click sent as
RViz's message; not on Jazzy. Not checked: the lab's network, the real service names (stock Crazyswarm2 names are
assumed), any real flight.
