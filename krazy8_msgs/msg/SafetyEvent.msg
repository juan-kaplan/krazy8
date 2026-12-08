# Why the safety node wants every drone landed. Published latched on /krazy8/safety_event, once per flight.
std_msgs/Header header
string trigger        # wall, room, pose_lost, separation, tracking or tilt
string[] drone_names  # the drones involved
float64 value         # what was measured: m, s for pose_lost, rad for tilt
float64 limit         # the limit it crossed, same unit
string text           # the reason in words, for the screen and the log
