# What the follower is doing. Published latched on /krazy8/follower_status: on a new plan and every 1 / status_rate s.
uint8 WAITING=0     # no usable plan yet
uint8 READY=1       # has the plan, holding its first setpoint or the end of the last segment
uint8 FOLLOWING=2   # a Follow goal is moving the plan time
uint32 plan_id      # the plan it holds (0 while WAITING)
uint8 state
uint8 segment       # Follow.Goal OUTBOUND, HOLD or RETURN while FOLLOWING, else 0
float32 progress    # 0 to 1 along the segment
float64 rate        # clock rate s: 1 is nominal, lower when a drone lags
float64 max_lag     # s, the largest lag of the drones behind the plan time
