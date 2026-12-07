"""Scenario (sim only): publishes the window pose, one origin per drone and the goal, as the lab will.

Topics (geometry_msgs/PoseStamped, reliable, volatile, every 1 / publish_rate s; header.frame_id left empty, the
frame is the world frame): window_topic, origin_topics (one per drone, in the order of drone_names), goal_topic.
Parameters: drone_names, window_topic, origin_topics, goal_topic, publish_rate (Hz), window_center (x, y, z),
window_quat (x, y, z, w), origins (flat: x, y, z of each drone, in the order of drone_names; more drones than
drone_names are ignored), goal (x, y, z).
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

D, S, DA, SA = (Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.DOUBLE_ARRAY,
                Parameter.Type.STRING_ARRAY)


class ScenarioNode(Node):
    def __init__(self):
        super().__init__("scenario_node")
        for name, type_ in [("drone_names", SA), ("window_topic", S), ("origin_topics", SA), ("goal_topic", S),
                            ("publish_rate", D), ("window_center", DA), ("window_quat", DA), ("origins", DA),
                            ("goal", DA)]:
            self.declare_parameter(name, type_)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        n = len(value("drone_names"))
        flat = value("origins")
        if len(flat) < 3 * n or len(value("origin_topics")) != n:
            raise ValueError("origins needs 3 values per drone and origin_topics one topic per drone")
        origins = [flat[3 * i:3 * i + 3] for i in range(n)]  # the first n: the scenario lists every drone
        # (topic, position, quaternion): the quaternion is the identity except for the window
        self.poses = [(value("window_topic"), value("window_center"), value("window_quat")),
                      (value("goal_topic"), value("goal"), [0.0, 0.0, 0.0, 1.0])]
        self.poses += [(t, o, [0.0, 0.0, 0.0, 1.0]) for t, o in zip(value("origin_topics"), origins)]
        self.pubs = [self.create_publisher(PoseStamped, topic, 1) for topic, _, _ in self.poses]
        self.create_timer(1.0 / value("publish_rate"), self.publish)

    def publish(self):
        """Send every pose once."""
        for pub, (_, (x, y, z), (qx, qy, qz, qw)) in zip(self.pubs, self.poses):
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
