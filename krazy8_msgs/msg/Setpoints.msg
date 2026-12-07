# One full-state setpoint per drone, streamed by the follower on /krazy8/setpoints and forwarded by the commander.
# World frame (header.frame_id), z up, yaw 0. Same field types as DroneTrajectory.
std_msgs/Header header
uint32 plan_id                        # the plan the setpoints come from
string[] drone_names                  # who each entry belongs to
geometry_msgs/Point[] position        # m
geometry_msgs/Vector3[] velocity      # m/s, already scaled by the clock rate
geometry_msgs/Vector3[] acceleration  # m/s^2, already scaled by the clock rate
