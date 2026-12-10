"""Planner: builds and checks the whole mission plan when asked, and publishes it only if every rule holds.

Inputs (geometry_msgs/PoseStamped, world frame, header.frame_id ignored): the window pose T_v, one origin per drone
and the goal. The latest message of each is kept.
Service /krazy8/make_plan (krazy8_msgs/Plan): plans for the request's drone_names (each one of ours; the origins
and the order of the plan). ok=true plus the plan_id when the plan passed; ok=false plus one line per reason
otherwise (nothing is published then): an unknown drone, a missing pose, a window pose that arrived more than
window_max_age ago (the window may move between levels, so a stale one is never used) or a rule that fails. The window
centre and rotation of each plan are logged.
Topic /krazy8/plan (krazy8_msgs/Trajectory, reliable, transient local): the last accepted plan.
Parameters: every field of krazy8_core.params.Params; drone_names (every drone the planner knows); window_topic;
window_max_age (s, node time); origin_topics (one per drone, same order); goal_topic; inputs_latched (false: inputs are best effort, volatile, which fits a publisher that keeps
publishing; true: reliable, transient local, for a publisher that sends each pose once).
"""

from dataclasses import fields

import numpy as np
import rclpy
from krazy8_core.checks import check_plan
from krazy8_core.geometry import window_from_pose
from krazy8_core.params import Params
from krazy8_core.plan import make_plan
from krazy8_msgs.msg import Trajectory
from krazy8_msgs.srv import Plan
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from .plan_msg import plan_to_msg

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
        self.topics = {"window": self.get_parameter_or_declare("window_topic", Parameter.Type.STRING),
                       "goal": self.get_parameter_or_declare("goal_topic", Parameter.Type.STRING)}
        self.window_max_age = self.get_parameter_or_declare("window_max_age", Parameter.Type.DOUBLE)
        origin_topics = self.get_parameter_or_declare("origin_topics", Parameter.Type.STRING_ARRAY)
        if len(origin_topics) != len(self.names):
            raise ValueError("origin_topics needs one topic per drone")
        self.topics.update(zip(self.names, origin_topics))

        latched = self.get_parameter_or_declare("inputs_latched", Parameter.Type.BOOL)
        qos = QoSProfile(depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE if latched else QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL if latched else QoSDurabilityPolicy.VOLATILE)
        self.latest = {}  # input key -> latest PoseStamped
        self.window_at = 0.0  # node time the latest window arrived
        for key, topic in self.topics.items():
            self.create_subscription(PoseStamped, topic, lambda msg, key=key: self.on_pose(key, msg), qos)

        self.plan_id = 0
        self.pub = self.create_publisher(Trajectory, "/krazy8/plan", QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Plan, "/krazy8/make_plan", self.on_request)

    def get_parameter_or_declare(self, name, type_):
        """Declare a typed parameter without a default and return its value (fails at start if it is missing)."""
        self.declare_parameter(name, type_)
        return self.get_parameter(name).value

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
        needed = ["window", "goal"] + names
        missing = [f"no pose yet on {self.topics[k]}" for k in needed if k not in self.latest]
        if missing:
            return None, missing
        age = self.get_clock().now().nanoseconds / 1e9 - self.window_at
        if age > self.window_max_age:
            return None, [f"the window pose is {age:.1f} s old (window_max_age {self.window_max_age} s)"]
        pose = self.latest["window"].pose
        self.get_logger().info(f"window centre {xyz(pose.position)}, rotation (x, y, z, w) "
                               f"{[pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]}")
        origins = np.array([xyz(self.latest[n].pose.position) for n in names])
        starts = np.array([xyz(s) for s in request.starts]) if request.starts else origins + [0, 0, self.p.takeoff_height]
        try:
            window = window_from_pose(xyz(pose.position), [pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                                           pose.orientation.w], self.p.window_normal_axis,
                                      self.p.min_normal_horizontal)
            plan = make_plan(starts, origins, xyz(self.latest["goal"].pose.position), window, self.p)
        except ValueError as e:
            return None, [str(e)]
        violations = [f"{v.rule} {tuple(names[i] for i in v.who)} at t={v.t:.2f} s: {v.value:.3f}"
                      for v in check_plan(plan, window, self.p)]
        return plan, violations


def main():
    rclpy.init()
    try:
        rclpy.spin(PlannerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: leave quietly
    except Exception:
        if rclpy.ok():
            raise  # a real error; after Ctrl-C the context is already closed and the spin fails: leave quietly
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
