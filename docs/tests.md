# What the longer tests cover

The tests that start a node in-process need the sourced ROS environment (`source scripts/env.sh`) and the package built
(they import the installed one).

- `krazy8_bringup/test/test_goal_click.py`: `GoalClickNode`: a click sets the goal (z = `goal_height`) and calls
  `/krazy8/next_level` only while the mission waits for a goal (WAIT_GOAL, BETWEEN); at any other time it is ignored.
- `krazy8_bringup/test/test_launch.py`: `real.launch.py` and `sim.launch.py` start the same krazy8 nodes with the same
  parameters, and the lab overlay reaches the safety node and the world view. `Node` is replaced by a recorder, so nothing
  starts.
- `krazy8_bringup/test/test_window_relay.py`: `WindowRelay`: the clock, the publisher and the logger are replaced, so each
  case is a list of calls.
- `krazy8_control/test/test_commander_arm.py`: `CommanderNode`'s takeoff with `arm`, against a fake Crazyswarm2 server node
  (real `/<name>/arm` and `/<name>/takeoff` services that record each call): with `arm` the level's drones are armed, and
  only then take off; a missing arm service or one that never answers refuses the takeoff and calls no takeoff; without
  `arm` nothing is armed; a safety event during the arm wait (the drones still IDLE) ends the takeoff in EMERGENCY and
  calls no takeoff; an emergency while the takeoff holds the lock waits for it and lands its drones.
- `krazy8_control/test/test_mission_wait_goal.py`: `MissionNode` with `wait_for_goal` (`goal:=rviz`), driven by hand (no
  planner, commander or follower): it waits in WAIT_GOAL, `/krazy8/next_level` starts the level there, a refused plan goes
  back to WAIT_GOAL (and stays ABORTED without `wait_for_goal`), BETWEEN does not start the next level by itself. Also:
  ABORTED is final, the late answer of a request that an emergency cut short changes nothing.
- `krazy8_control/test/test_planner_origins.py`: `PlannerNode` with a fake `/poses`, window and goal: the plan starts above
  the drone's latest still pose (start) and returns to its first one (home); a drone moved by hand is refused.
