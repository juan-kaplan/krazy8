"""Scenario (sim only): publishes the window pose, one origin per drone and the goal, as the lab will. The window
moves between levels: it is the window of the level in the latest /krazy8/mission_status (level 1 before the first
status), so it changes while the drones are on the floor, never during a level.

Topics (geometry_msgs/PoseStamped, reliable, volatile, every 1 / publish_rate s; header.frame_id left empty, the
frame is the world frame): window_topic, origin_topics (one per drone, in the order of drone_names), goal_topic.
Topic /krazy8/mission_status (krazy8_msgs/MissionStatus, reliable, transient local) in.
Parameters: drone_names, window_topic, origin_topics, goal_topic, publish_rate (Hz), window_centers (flat: x, y, z of
the window of each level; a level past the last one uses the last), window_quats (flat: x, y, z, w of each level),
origins (flat: x, y, z of each drone, in the order of drone_names; more drones than
drone_names are ignored), goal (x, y, z).
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.msg import MissionStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

D, S, DA, SA = (Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.DOUBLE_ARRAY,
                Parameter.Type.STRING_ARRAY)


def level_window(centers, quats, level):
    """(centre, quaternion) of the window of a level (1, 2, ...); a level past the last window uses the last."""
    i = min(level, len(centers) // 3) - 1
    return centers[3 * i:3 * i + 3], quats[4 * i:4 * i + 4]


class ScenarioNode(Node):
    def __init__(self):
        super().__init__("scenario_node")
        for name, type_ in [("drone_names", SA), ("window_topic", S), ("origin_topics", SA), ("goal_topic", S),
                            ("publish_rate", D), ("window_centers", DA), ("window_quats", DA), ("origins", DA),
                            ("goal", DA)]:
            self.declare_parameter(name, type_)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        n = len(value("drone_names"))
        flat = value("origins")
        if len(flat) < 3 * n or len(value("origin_topics")) != n:
            raise ValueError("origins needs 3 values per drone and origin_topics one topic per drone")
        origins = [flat[3 * i:3 * i + 3] for i in range(n)]  # the first n: the scenario lists every drone
        self.windows = (value("window_centers"), value("window_quats"))
        self.level = 1  # the window of this level is published
        # (topic, position, quaternion): the quaternion is the identity except for the window, which publish() sets
        self.poses = [(value("window_topic"), None, None), (value("goal_topic"), value("goal"), [0.0, 0.0, 0.0, 1.0])]
        self.poses += [(t, o, [0.0, 0.0, 0.0, 1.0]) for t, o in zip(value("origin_topics"), origins)]
        self.pubs = [self.create_publisher(PoseStamped, topic, 1) for topic, _, _ in self.poses]
        self.create_subscription(MissionStatus, "/krazy8/mission_status", lambda msg: setattr(self, "level", msg.level),
                                 QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / value("publish_rate"), self.publish)

    def publish(self):
        """Send every pose once."""
        poses = [(None, *level_window(*self.windows, self.level))] + self.poses[1:]
        for pub, (_, (x, y, z), (qx, qy, qz, qw)) in zip(self.pubs, poses):
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
            msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
            msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
            pub.publish(msg)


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
