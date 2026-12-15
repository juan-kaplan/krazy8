"""Scenario (sim only): publishes the window pose and the goal (docs/nodes.md)."""

import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.msg import MissionStatus
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

D, S, DA, SA = (Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.DOUBLE_ARRAY, Parameter.Type.STRING_ARRAY)


def level_window(centers, quats, level):
    """(centre, quaternion) of the window of a level (1, 2, ...); a level past the last window uses the last."""
    i = min(level, len(centers) // 3) - 1
    return centers[3 * i : 3 * i + 3], quats[4 * i : 4 * i + 4]


class ScenarioNode(Node):
    def __init__(self):
        super().__init__("scenario_node")
        for name, type_ in [
            ("drone_names", SA),
            ("window_topic", S),
            ("goal_topic", S),
            ("publish_rate", D),
            ("window_centers", DA),
            ("window_quats", DA),
            ("start_positions", DA),
            ("goal", DA),
            ("poses_topic", S),
        ]:
            self.declare_parameter(name, type_)
        self.declare_parameter("publish_poses", False)  # only the planner-only launch sets it
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.names = list(value("drone_names"))
        flat = value("start_positions")
        if len(flat) < 3 * len(self.names):
            raise ValueError("start_positions needs 3 values per drone")
        self.parked = [
            flat[3 * i : 3 * i + 3] for i in range(len(self.names))
        ]  # the first n: the scenario lists every drone
        self.windows = (value("window_centers"), value("window_quats"))
        self.level = 1  # the window of this level is published
        self.goal = value("goal")
        self.window_pub = self.create_publisher(PoseStamped, value("window_topic"), 1)
        self.goal_pub = self.create_publisher(
            PoseStamped,
            value("goal_topic"),
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.poses_pub = None
        if value("publish_poses"):
            self.poses_pub = self.create_publisher(
                NamedPoseArray, value("poses_topic"), QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
            )
        self.create_subscription(
            MissionStatus,
            "/krazy8/mission_status",
            lambda msg: setattr(self, "level", msg.level),
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.create_timer(1.0 / value("publish_rate"), self.publish)

    def publish(self):
        """Send every pose once."""
        stamp = self.get_clock().now().to_msg()
        for pub, (position, quat) in (
            (self.window_pub, level_window(*self.windows, self.level)),
            (self.goal_pub, (self.goal, [0.0, 0.0, 0.0, 1.0])),
        ):
            msg = PoseStamped()
            msg.header.stamp = stamp
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = position
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = quat
            pub.publish(msg)
        if self.poses_pub is not None:
            msg = NamedPoseArray()
            msg.header.stamp = stamp
            for name, (x, y, z) in zip(self.names, self.parked):
                named = NamedPose(name=name)
                named.pose.position.x, named.pose.position.y, named.pose.position.z = x, y, z
                msg.poses.append(named)
            self.poses_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScenarioNode())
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
