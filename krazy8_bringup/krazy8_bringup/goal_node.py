"""Goal (lab): publishes a fixed OBJETIVO as a PoseStamped (docs/nodes.md)."""

import time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy


class GoalNode(Node):
    def __init__(self):
        super().__init__("goal_node")
        self.declare_parameter("goal_topic", Parameter.Type.STRING)
        self.declare_parameter("goal", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("publish_rate", 1.0)
        self.goal = list(self.get_parameter("goal").value)
        if len(self.goal) != 3:
            raise ValueError(f"goal needs x, y, z, got {self.goal}")
        topic = self.get_parameter("goal_topic").value
        self.pub = self.create_publisher(
            PoseStamped,
            topic,
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.create_timer(1.0 / self.get_parameter("publish_rate").value, self.publish)
        self.get_logger().info(f"publishing the goal {self.goal} on {topic}")
        self.publish()

    def publish(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter("frame_id").value
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.goal
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(GoalNode())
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
