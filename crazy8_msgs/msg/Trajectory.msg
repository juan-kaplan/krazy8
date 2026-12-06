# The whole mission plan, sampled at a fixed period. Published latched on /crazy8/plan.
uint32 plan_id                    # 1, 2, ...: grows with every accepted plan
float64 dt                        # s, time between samples (sample k is at k * dt)
string[] drone_names              # who each entry of `drones` belongs to
string[] labels                   # phase of each sample: assemble, formation, morph, cross, hold, disassemble
DroneTrajectory[] drones          # in the order of drone_names
