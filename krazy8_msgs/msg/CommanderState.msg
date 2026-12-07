# What the commander is doing with each drone. Published latched on /krazy8/commander_state.
uint8 IDLE=0         # motors off or landed, nothing commanded
uint8 HIGH_LEVEL=1   # the drone's own takeoff / land / go_to commands
uint8 STREAMING=2    # the follower's setpoints, forwarded to the drones
uint8 EMERGENCY=3    # landing after a fault; stays until the commander restarts
string[] drone_names
uint8[] modes        # one per drone, same order
string reason        # why the last change happened, or empty
