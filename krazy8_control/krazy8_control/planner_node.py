"""Planner: builds and checks the whole mission plan when asked, and publishes it only if every rule holds.

Inputs (header.frame_id ignored, the latest of each is kept): the window pose T_v and the goal (geometry_msgs/PoseStamped;
the window best effort, the goal both volatile and transient local, so a publisher that sends it once also matches)
and the drones' poses on poses_topic (NamedPoseArray, best effort). A drone has two points (krazy8_control.origin), both
its own steady pose on the floor (the mean of origin_window s in which it moved less than origin_max_motion, below
origin_max_height; there is no origin topic): home, the first of the launch (the plan returns to it and lands there),
and start, the latest (the plan starts above it). A start farther than home_max_offset (m, horizontal) from home
refuses the plan. Both are logged at each plan.
Service /krazy8/make_plan (krazy8_msgs/Plan): plans for the request's drone_names (each one of ours; the origins
and the order of the plan). ok=true plus the plan_id when the plan passed; ok=false plus one line per reason
otherwise (nothing is published then): an unknown drone, a missing pose, a window pose that arrived more than
window_max_age ago (the window may move between levels, so a stale one is never used) or a rule that fails. The window
centre and rotation of each plan are logged.
Topic /krazy8/plan (krazy8_msgs/Trajectory, reliable, transient local): the last accepted plan.
Parameters: every field of krazy8_core.params.Params; drone_names (every drone the planner knows); window_topic;
window_max_age (s, node time); home_max_offset; goal_topic; poses_topic; origin_window, origin_max_motion, origin_max_height.
"""

from dataclasses import fields

import time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_core.checks import check_plan
from krazy8_core.geometry import window_from_pose
from krazy8_core.params import Params
from krazy8_core.plan import make_plan
from krazy8_msgs.msg import Trajectory
from krazy8_msgs.srv import Plan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from .origin import Origins
from .plan_msg import plan_to_msg
from .pose_input import PoseInput

PARAM_TYPES = {np.ndarray: Parameter.Type.DOUBLE_ARRAY, str: Parameter.Type.STRING, float: Parameter.Type.DOUBLE}


def xyz(p):
    """Point or position as a list."""
    return [p.x, p.y, p.z]


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        for f in fields(Params):
            self.declare_parameter(f.name, PARAM_TYPES[f.type])
        self.p = Params.from_dict({f.name: self.get_parameter(f.name).value for f in fields(Params)})
        self.names = self.get_parameter_or_declare("drone_names", Parameter.Type.STRING_ARRAY)
        self.topics = {
            "window": self.get_parameter_or_declare("window_topic", Parameter.Type.STRING),
            "goal": self.get_parameter_or_declare("goal_topic", Parameter.Type.STRING),
        }
        self.window_max_age = self.get_parameter_or_declare("window_max_age", Parameter.Type.DOUBLE)
        self.origins = Origins(
            self.names,
            *(
                self.get_parameter_or_declare(k, Parameter.Type.DOUBLE)
                for k in ("origin_window", "origin_max_motion", "origin_max_height")
            ),
        )  # each drone's own pose on the floor
        self.home_max_offset = self.get_parameter_or_declare("home_max_offset", Parameter.Type.DOUBLE)
        self.latest = {}  # "window" or "goal" -> latest PoseStamped
        self.window_at = 0.0  # node time the latest window arrived
        # The window streams (best effort matches the lab's reliable publisher too). The goal may be sent once
        # (transient local) or continuously (volatile): one subscription of each kind, so either publisher matches.
        self.create_subscription(
            PoseStamped,
            self.topics["window"],
            lambda msg: self.on_pose("window", msg),
            QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT),
        )
        for durability in (QoSDurabilityPolicy.VOLATILE, QoSDurabilityPolicy.TRANSIENT_LOCAL):
            self.create_subscription(
                PoseStamped,
                self.topics["goal"],
                lambda msg: self.on_pose("goal", msg),
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=durability),
            )
        PoseInput(self, self.get_parameter_or_declare("poses_topic", Parameter.Type.STRING), self.names, self.on_drone)

        self.plan_id = 0
        self.pub = self.create_publisher(
            Trajectory,
            "/krazy8/plan",
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.create_service(Plan, "/krazy8/make_plan", self.on_request)

    def get_parameter_or_declare(self, name, type_):
        """Declare a typed parameter without a default and return its value (fails at start if it is missing)."""
        self.declare_parameter(name, type_)
        return self.get_parameter(name).value

    def on_drone(self, name, msg):
        p = msg.pose.position
        self.origins.add(name, self.get_clock().now().nanoseconds / 1e9, [p.x, p.y, p.z])

    def on_pose(self, key, msg):
        self.latest[key] = msg
        if key == "window":
            self.window_at = self.get_clock().now().nanoseconds / 1e9

    def on_request(self, request, response):
        """Build and check the plan; publish it only if it passes."""
        plan, response.violations = self.build(request)
        response.ok = not response.violations
        if response.ok:
            self.plan_id += 1
            response.plan_id = self.plan_id
            self.pub.publish(plan_to_msg(plan, self.plan_id, request.drone_names))
            self.get_logger().info(f"plan {self.plan_id} published")
        else:
            self.get_logger().warning(f"plan refused: {'; '.join(response.violations)}")
        return response

    def build(self, request):
        """(plan, reasons): the plan and no reasons if it was made and passes, else None and one line per reason."""
        names = list(request.drone_names)
        unknown = [f"unknown drone {n}" for n in names if n not in self.names]
        if unknown or not names:
            return None, unknown or ["no drones asked for"]
        missing = [f"no pose yet on {self.topics[k]}" for k in ("window", "goal") if k not in self.latest]
        missing += [
            f"no steady origin yet for {n} (moving, in the air or no pose on the mocap topic)"
            for n in names
            if self.origins.get(n) is None
        ]
        if missing:
            return None, missing
        moved = [
            f"{n} is {d:.2f} m from its first origin: put it back or restart the launch"
            for n in names
            if (d := np.linalg.norm(self.origins.get(n)[:2] - self.origins.home(n)[:2])) > self.home_max_offset
        ]
        if moved:
            return None, moved
        age = self.get_clock().now().nanoseconds / 1e9 - self.window_at
        if age > self.window_max_age:
            return None, [f"the window pose is {age:.1f} s old (window_max_age {self.window_max_age} s)"]
        pose = self.latest["window"].pose
        self.get_logger().info(
            f"window centre {xyz(pose.position)}, rotation (x, y, z, w) "
            f"{[pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]}"
        )
        pads = np.array([self.origins.get(n) for n in names])  # where each drone sits now (its start)
        origins = np.array([self.origins.home(n) for n in names])  # where each one returns and lands
        starts = np.array([xyz(s) for s in request.starts]) if request.starts else pads + [0, 0, self.p.takeoff_height]
        self.get_logger().info(
            "start / home: "
            + "; ".join(
                f"{n} {np.round(a, 3).tolist()} / {np.round(h, 3).tolist()}" for n, a, h in zip(names, pads, origins)
            )
        )
        try:
            window = window_from_pose(
                xyz(pose.position),
                [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                self.p.window_normal_axis,
                self.p.min_normal_horizontal,
            )
            plan = make_plan(starts, origins, xyz(self.latest["goal"].pose.position), window, self.p)
        except ValueError as e:
            return None, [str(e)]
        violations = [
            f"{v.rule} {tuple(names[i] for i in v.who)} at t={v.t:.2f} s: {v.value:.3f}"
            for v in check_plan(plan, window, self.p)
        ]
        return plan, violations


def main():
    rclpy.init()
    try:
        rclpy.spin(PlannerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: leave quietly
    except Exception:
        time.sleep(0.3)  # a take_message failure while Ctrl-C shuts the context down in another thread: let it finish
        if rclpy.ok():
            raise  # a real error; after Ctrl-C the context is already closed and the spin fails: leave quietly
    finally:
        try:
            rclpy.try_shutdown()  # Ctrl-C may have shut the context down in another thread already
        except RuntimeError:
            pass  # rclpy's own check races with that thread: it is shut down either way


if __name__ == "__main__":
    main()
