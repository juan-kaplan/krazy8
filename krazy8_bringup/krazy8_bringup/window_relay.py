"""Window relay (lab and sim): takes the window from the lab's own mocap stream, so no other group's node is needed. It
subscribes to poses_topic (NamedPoseArray, best effort), picks the body named window_body and republishes its pose as a
PoseStamped on window_topic (best effort; header frame frame_id, stamp of the mocap message). Every node that needs the
window reads window_topic.

Diagnosis (the node's main use at the lab), checked every check_period s:
- window_body missing from /poses for more than missing_timeout s: one warning with the body names it does see, again only
  when those names change; an info line when the body is back.
- /poses itself silent for more than poses_timeout s (or never seen since the start): one warning, an info line when it is back.
Parameters: poses_topic, window_topic, window_body, frame_id, missing_timeout (s), poses_timeout (s), check_period (s).
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

S, D = Parameter.Type.STRING, Parameter.Type.DOUBLE
BEST_EFFORT = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)


class WindowRelay(Node):
    def __init__(self):
        super().__init__("window_relay")
        for name, type_ in [("poses_topic", S), ("window_topic", S)]:
            self.declare_parameter(name, type_)
        for name, default in [
            ("window_body", "Ventana1"),
            ("frame_id", "world"),
            ("missing_timeout", 3.0),
            ("poses_timeout", 2.0),
            ("check_period", 1.0),
        ]:
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.body, self.frame = value("window_body"), value("frame_id")
        self.missing_timeout, self.poses_timeout = value("missing_timeout"), value("poses_timeout")
        self.poses_topic = value("poses_topic")
        self.now = lambda: self.get_clock().now().nanoseconds * 1e-9  # the node's clock: sim time in a replay
        self.started = self.now()
        self.last_poses = None  # when /poses last arrived
        self.first_poses = None  # when /poses first arrived
        self.last_window = None  # when the window body last arrived
        self.names = []  # the bodies of the latest /poses message
        self.poses_down = False  # a "no /poses" warning is out
        self.warned_names = None  # the body names of the "window missing" warning that is out (None: no warning)
        self.pub = self.create_publisher(PoseStamped, value("window_topic"), BEST_EFFORT)
        self.create_subscription(NamedPoseArray, self.poses_topic, self.on_poses, BEST_EFFORT)
        self.create_timer(value("check_period"), self.check)
        self.get_logger().info(f"relaying the body {self.body!r} of {self.poses_topic} to {value('window_topic')}")

    def on_poses(self, msg):
        now = self.now()
        self.last_poses = now
        if self.first_poses is None:
            self.first_poses = now
        self.names = [p.name for p in msg.poses]
        for named in msg.poses:
            if named.name == self.body:
                out = PoseStamped()
                out.header.stamp, out.header.frame_id = msg.header.stamp, self.frame
                out.pose = named.pose
                self.pub.publish(out)
                self.last_window = now
                return

    def check(self):
        now = self.now()
        since_poses = now - (self.last_poses if self.last_poses is not None else self.started)
        if since_poses > self.poses_timeout:  # /poses is silent (or never came)
            if not self.poses_down:
                seen = "since the start" if self.last_poses is None else f"for {since_poses:.1f} s"
                self.get_logger().warning(
                    f"no message on {self.poses_topic} {seen}: is the mocap stream up? The window "
                    f"cannot be relayed (check `ros2 topic hz {self.poses_topic}`)"
                )
                self.poses_down = True
            return
        if self.last_poses is None:
            return  # still within the grace period of the start
        if self.poses_down:
            self.get_logger().info(f"{self.poses_topic} is back")
            self.poses_down = False
        # the window body has not been in /poses for a while (since the first /poses message if never)
        since_window = now - max(
            self.last_window if self.last_window is not None else self.first_poses, self.first_poses
        )
        if since_window <= self.missing_timeout:
            if self.warned_names is not None:
                self.get_logger().info(f"the body {self.body!r} is back in {self.poses_topic}")
                self.warned_names = None
            return
        names = sorted(self.names)
        if names != self.warned_names:  # one warning, then again only when the names change
            self.warned_names = names
            self.get_logger().warning(
                f"the window body {self.body!r} is not in {self.poses_topic}; bodies seen: "
                f"{names or 'none (the message has no bodies)'}. Check window_body and the "
                "mocap's rigid body name"
            )


def main():
    rclpy.init()
    try:
        rclpy.spin(WindowRelay())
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
