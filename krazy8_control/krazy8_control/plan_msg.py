"""Plan <-> krazy8_msgs/Trajectory, the two directions of the same conversion (the follower uses msg_to_plan)."""

import numpy as np
from krazy8_core.plan import Plan
from krazy8_msgs.msg import DroneTrajectory, Trajectory
from geometry_msgs.msg import Point, Vector3


def plan_to_msg(plan, plan_id, names) -> Trajectory:
    """Trajectory message of a plan; `names` are the drones in the plan's order."""
    msg = Trajectory(
        plan_id=plan_id, dt=float(plan.t[1] - plan.t[0]), drone_names=list(names), labels=[str(x) for x in plan.label]
    )
    for pos, vel, acc in zip(plan.pos, plan.vel, plan.acc):
        msg.drones.append(
            DroneTrajectory(
                position=[Point(x=a, y=b, z=c) for a, b, c in pos],
                velocity=[Vector3(x=a, y=b, z=c) for a, b, c in vel],
                acceleration=[Vector3(x=a, y=b, z=c) for a, b, c in acc],
            )
        )
    return msg


def msg_to_plan(msg) -> Plan:
    """Plan of a trajectory message."""

    def arrays(field):
        return np.array([[[v.x, v.y, v.z] for v in getattr(d, field)] for d in msg.drones])

    pos = arrays("position")
    return Plan(
        np.arange(pos.shape[1]) * msg.dt,
        pos,
        arrays("velocity"),
        arrays("acceleration"),
        np.array(msg.labels, dtype=object),
    )
