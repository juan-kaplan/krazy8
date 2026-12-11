"""The drones' poses as the lab's mocap gives them: one NamedPoseArray topic (`/poses`, best effort) with a body per
drone, named like the drone. Every wanted body becomes a PoseStamped for `callback(name, msg)`."""

from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class PoseInput:
    def __init__(self, node, topic, names, callback):
        self.names, self.callback = set(names), callback
        node.create_subscription(NamedPoseArray, topic, self.on_poses,
                                 QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))

    def on_poses(self, msg):
        for named in msg.poses:
            if named.name in self.names:
                self.callback(named.name, PoseStamped(header=msg.header, pose=named.pose))
