"""The drones' poses as the lab's mocap gives them: one NamedPoseArray topic (`/poses`, best effort) with a body per
drone, named like the drone. Every wanted body becomes a PoseStamped for `callback(name, msg)`."""

from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class PoseInput:
    def __init__(self, node, topic, names, callback, max_rate=None):
        """`max_rate` (Hz): hand on at most this many messages per second (None: all). A node that only needs the latest
        pose saves the Python cost of every message of the 120 Hz stream."""
        self.names, self.callback, self.clock = set(names), callback, node.get_clock()
        self.period, self.last = (0.0 if not max_rate else 1.0 / max_rate), None
        node.create_subscription(NamedPoseArray, topic, self.on_poses,
                                 QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))

    def on_poses(self, msg):
        now = self.clock.now().nanoseconds / 1e9
        if self.last is not None and 0.0 <= now - self.last < self.period:
            return
        self.last = now
        for named in msg.poses:
            if named.name in self.names:
                self.callback(named.name, PoseStamped(header=msg.header, pose=named.pose))
