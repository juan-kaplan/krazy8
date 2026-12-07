"""Sim pose (sim only): the sim server publishes TF only, this turns it into one PoseStamped per drone, as the lab's
mocap does.

Topics (geometry_msgs/PoseStamped, best effort, volatile, every 1 / pose_rate s; frame_id world_frame): pose_topics,
one per drone in the order of drone_names. TF in: world_frame -> each drone name.
Parameters: drone_names, pose_topics, world_frame, pose_rate (Hz).
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener


class SimPoseNode(Node):
    def __init__(self):
        super().__init__("sim_pose_node")
        for name, type_ in [("drone_names", Parameter.Type.STRING_ARRAY), ("pose_topics", Parameter.Type.STRING_ARRAY),
                            ("world_frame", Parameter.Type.STRING), ("pose_rate", Parameter.Type.DOUBLE)]:
            self.declare_parameter(name, type_)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.names = value("drone_names")
        if len(value("pose_topics")) != len(self.names):
            raise ValueError("pose_topics needs one topic per drone")
        self.frame = value("world_frame")
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)  # like a mocap stream
        self.pubs = [self.create_publisher(PoseStamped, topic, qos) for topic in value("pose_topics")]
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_timer(1.0 / value("pose_rate"), self.publish)

    def publish(self):
        """Send the latest pose of every drone the TF knows."""
        for name, pub in zip(self.names, self.pubs):
            try:
                t = self.tf.lookup_transform(self.frame, name, rclpy.time.Time())
            except TransformException:
                continue  # the sim has not published yet
            msg = PoseStamped()
            msg.header.stamp = t.header.stamp
            msg.header.frame_id = self.frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
            msg.pose.orientation = t.transform.rotation
            pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(SimPoseNode())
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
