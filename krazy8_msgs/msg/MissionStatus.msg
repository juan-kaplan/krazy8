# Where the mission is. Published latched on /krazy8/mission_status, on every state change.
# The states are the mission node's: IDLE, PLANNING, TAKEOFF, REPLAN, STREAM, OUTBOUND, HOLD, RETURN, LAND, BETWEEN,
# DONE and ABORTED.
string state
uint8 level           # the level being flown; in BETWEEN the next one
string[] drone_names  # the drones of that level
