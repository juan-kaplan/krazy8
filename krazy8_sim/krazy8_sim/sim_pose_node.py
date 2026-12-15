"""Sim pose (sim only): the sim server publishes TF only, this turns it into the lab's mocap topic: one NamedPoseArray
with a body per drone, named like it, plus the window as the body window_body (the lab's `Ventana1`), taken from
sim_window_topic (PoseStamped, the scenario's window; window_relay then makes window_topic from /poses, as in the lab).

Topic poses_topic (motion_capture_tracking_interfaces/NamedPoseArray, best effort, volatile, every 1 / pose_rate s;
frame_id poses_frame) out. TF in: world_frame -> each drone name.
Parameters: drone_names, poses_topic, poses_frame, world_frame, pose_rate (Hz), window_body, sim_window_topic.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener


class SimPoseNode(Node):
    def __init__(self):
        super().__init__("sim_pose_node")
        for name, type_ in [
            ("drone_names", Parameter.Type.STRING_ARRAY),
            ("poses_topic", Parameter.Type.STRING),
            ("poses_frame", Parameter.Type.STRING),
            ("world_frame", Parameter.Type.STRING),
            ("pose_rate", Parameter.Type.DOUBLE),
            ("window_body", Parameter.Type.STRING),
            ("sim_window_topic", Parameter.Type.STRING),
        ]:
            self.declare_parameter(name, type_)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.names = value("drone_names")
        self.frame, self.poses_frame = value("world_frame"), value("poses_frame")
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)  # like the lab's mocap stream
        self.pub = self.create_publisher(NamedPoseArray, value("poses_topic"), qos)
        self.window_body, self.window = value("window_body"), None  # the scenario's latest window pose
        self.create_subscription(PoseStamped, value("sim_window_topic"), lambda m: setattr(self, "window", m), 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_timer(1.0 / value("pose_rate"), self.publish)

    def publish(self):
        """Send the latest pose of every drone the TF knows, in one message."""
        msg = NamedPoseArray()
        for name in self.names:
            try:
                t = self.tf.lookup_transform(self.frame, name, rclpy.time.Time())
            except TransformException:
                continue  # the sim has not published yet
            msg.header.stamp = t.header.stamp
            named = NamedPose(name=name)
            named.pose.position.x, named.pose.position.y, named.pose.position.z = (
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z,
            )
            named.pose.orientation = t.transform.rotation
            msg.poses.append(named)
        if msg.poses and self.window is not None:  # the lab's mocap has the window among its bodies
            msg.poses.append(NamedPose(name=self.window_body, pose=self.window.pose))
        if msg.poses:
            msg.header.frame_id = self.poses_frame
            self.pub.publish(msg)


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
