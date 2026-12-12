# Lab slot: commands in order (Jazzy laptop)

Short version of the README's "Flying in the lab". Workspace: `~/Documents/robotica_avanzada/crazyflie_ws`. Flights only
with a teacher. The lab's network details (domain, addresses) are in the lab handout and never in this repo.

## Once, before the slot (no lab needed)

```bash
cd ~/Documents/robotica_avanzada/crazyflie_ws
cp -r src/krazy8/krazy8_bringup/config/lab.example src/krazy8/krazy8_bringup/config/lab   # git-ignored; already made on this laptop
```

Edit `src/krazy8/krazy8_bringup/config/lab/`; every value has a comment. Fill in at the lab:
- `planner.yaml`: `window_radius` (0.2286 is another group's number, not measured) and `window_normal_axis` (x).
- `common.yaml`: `drone_names` (the drones the lab gives us, in order; or pass `drones:=` at launch).
- the goal: `goal:=x,y,z` at launch (level-3 goals must be within 1.76 m of the centre in x and y).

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
4. **Launch** (level N flies the first N drones listed; `rviz:=false` without a screen):
   ```bash
   ros2 launch krazy8_bringup real.launch.py drones:=cf2,cf5 levels:=1 goal:=1.7,0.0,1.0 \
       lab:=$PWD/src/krazy8/krazy8_bringup/config/lab
   ```
5. **Read the log before the takeoff:** the window the planner read and `start / home: ...` per drone. If it prints
   `no pose yet`, `no steady origin yet` or `no takeoff service yet`, the mission ends `ABORTED` without moving.
6. **Between levels** (`BETWEEN`, drones on the floor): move the window, then
   ```bash
   ros2 service call /krazy8/next_level std_srvs/srv/Trigger
   ```
   and `levels:=1,2,3` runs all three.
7. **End:** after `DONE`, Ctrl-C. **Ctrl-C does not land anything:** never use it while a drone flies.
8. **Emergency:** our safety node lands by itself. Otherwise the teacher: `ros2 service call /cfN/land crazyflie_interfaces/srv/Land`
   or the lab's own landing or motor cut. Keep the lab's emergency stop in reach the whole flight.

## Checked on this laptop (no lab)

Build, tests, the sim mission and the lab launch without drones (`real.launch.py drones:=cf3 levels:=1 goal:=1.7,0.0,1.0
rviz:=false lab:=<config/lab>`: nodes start, goal logged, mission in `IDLE`, Ctrl-C clean). Not checked: the lab's network,
the real service names (stock Crazyswarm2 names are assumed), any real flight.
