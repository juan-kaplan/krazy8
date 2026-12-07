"""Commander: the only node that talks to the drones. It keeps each drone's mode and takes and lands them on
Crazyswarm2's per-drone services. Modes: IDLE, HIGH_LEVEL, EMERGENCY (STREAMING comes with the follower).

Action /krazy8/set_mode (krazy8_msgs/SetMode): TAKEOFF (only if every drone is IDLE: takeoff to origin +
takeoff_height, done when every drone has been within takeoff_tolerance of its hover point for settle_time) and LAND
(done when every drone has been at z <= land_height + landed_margin for landed_time; the drones go IDLE).
Topic /krazy8/commander_state (krazy8_msgs/CommanderState, reliable, transient local): on every change and every
1 / state_rate s.
Topic /krazy8/mission_heartbeat (std_msgs/Empty) in: while flying (HIGH_LEVEL), no heartbeat for mission_timeout
lands every drone and switches to EMERGENCY (reason mission_lost), which lasts until this node restarts.
Topics in: pose_topics (geometry_msgs/PoseStamped, best effort) and origin_topics, one per drone in the order of
drone_names. Services called: /<name>/takeoff and /<name>/land (crazyflie_interfaces).
Parameters: drone_names, pose_topics, origin_topics, takeoff_height, takeoff_duration, takeoff_tolerance,
settle_time, takeoff_timeout, land_height, land_duration, landed_margin, landed_time, land_timeout, state_rate,
mission_timeout. All times are in node (sim) time. The action runs in its own thread; a timer checks it.
"""

import threading

import numpy as np
import rclpy
from crazyflie_interfaces.srv import Land, Takeoff
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.action import SetMode
from krazy8_msgs.msg import CommanderState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Empty

from .hold import held, held_since

D, S, DA, SA = (Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.DOUBLE_ARRAY, Parameter.Type.STRING_ARRAY)
IDLE, HIGH_LEVEL, STREAMING, EMERGENCY = (CommanderState.IDLE, CommanderState.HIGH_LEVEL, CommanderState.STREAMING,
                                          CommanderState.EMERGENCY)


class Job:
    """The running SetMode goal: what it waits for, since when it holds, and how it ended."""

    def __init__(self, mode, start):
        self.mode, self.start, self.since = mode, start, None
        self.done = threading.Event()
        self.ok, self.message = False, ""

    def finish(self, ok, message=""):
        if not self.done.is_set():
            self.ok, self.message = ok, message
            self.done.set()


class CommanderNode(Node):
    def __init__(self):
        super().__init__("commander_node")
        for name, type_ in [("drone_names", SA), ("pose_topics", SA), ("origin_topics", SA), ("takeoff_height", D),
                            ("takeoff_duration", D), ("takeoff_tolerance", D), ("settle_time", D),
                            ("takeoff_timeout", D), ("land_height", D), ("land_duration", D), ("landed_margin", D),
                            ("landed_time", D), ("land_timeout", D), ("state_rate", D), ("mission_timeout", D)]:
            self.declare_parameter(name, type_)
        self.p = {p: self.get_parameter(p).value for p in self._parameters}
        self.names = self.p["drone_names"]
        if len(self.p["pose_topics"]) != len(self.names) or len(self.p["origin_topics"]) != len(self.names):
            raise ValueError("pose_topics and origin_topics need one topic per drone")
        self.modes = {n: IDLE for n in self.names}
        self.reason = ""
        self.job = None
        self.latest = {}  # drone name -> latest pose, and (name, "origin") -> latest origin
        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for name, pose_topic, origin_topic in zip(self.names, self.p["pose_topics"], self.p["origin_topics"]):
            for key, topic in [(name, pose_topic), ((name, "origin"), origin_topic)]:
                self.create_subscription(PoseStamped, topic, lambda msg, key=key: self.latest.update({key: msg}),
                                         best_effort)
        self.last_beat = self.now()
        self.create_subscription(Empty, "/krazy8/mission_heartbeat", lambda _: setattr(self, "last_beat", self.now()),
                                 10)
        self.takeoff = {n: self.create_client(Takeoff, f"/{n}/takeoff") for n in self.names}
        self.land = {n: self.create_client(Land, f"/{n}/land") for n in self.names}
        self.state_pub = self.create_publisher(CommanderState, "/krazy8/commander_state", QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionServer(self, SetMode, "/krazy8/set_mode", self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.REJECT,
                                   callback_group=ReentrantCallbackGroup())  # execute blocks; the timer must run
        self.create_timer(1.0 / self.p["state_rate"], self.on_timer)
        self.publish_state()

    def now(self):
        """Node time in seconds (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds / 1e9

    def set_modes(self, mode, reason):
        self.modes = {n: mode for n in self.names}
        self.reason = reason
        self.get_logger().info(f"modes -> {mode} ({reason})")
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(CommanderState(drone_names=list(self.names), modes=[self.modes[n] for n in self.names],
                                              reason=self.reason))

    def on_goal(self, goal):
        busy = self.job is not None and not self.job.done.is_set()
        return GoalResponse.REJECT if busy else GoalResponse.ACCEPT

    def execute(self, goal_handle):
        """Start the goal's commands, wait for the timer to finish it, report."""
        self.job = job = Job(goal_handle.request.mode, self.now())
        if EMERGENCY in self.modes.values():
            job.finish(False, "emergency")
        elif job.mode == SetMode.Goal.TAKEOFF:
            self.start_takeoff(job)
        elif job.mode == SetMode.Goal.LAND:
            self.send_land()
        else:
            job.finish(False, f"unknown mode {job.mode}")
        while not job.done.wait(1.0) and rclpy.ok():  # wake up to notice a shutdown
            pass
        job.finish(False, "shutdown")  # no effect if the goal already ended
        (goal_handle.succeed if job.ok else goal_handle.abort)()
        return SetMode.Result(ok=job.ok, message=job.message)

    def start_takeoff(self, job):
        if any(m != IDLE for m in self.modes.values()):
            return job.finish(False, "takeoff needs every drone IDLE")
        missing = [n for n in self.names if n not in self.latest or (n, "origin") not in self.latest]
        not_ready = [n for n, c in self.takeoff.items() if not c.service_is_ready()]
        if missing or not_ready:
            return job.finish(False, f"no pose or origin yet: {missing}; no takeoff service yet: {not_ready}")
        for n in self.names:
            z = self.latest[(n, "origin")].pose.position.z + self.p["takeoff_height"]  # absolute height
            self.takeoff[n].call_async(Takeoff.Request(height=z, duration=Duration(
                seconds=self.p["takeoff_duration"]).to_msg()))
        self.set_modes(HIGH_LEVEL, "takeoff")

    def send_land(self):
        for client in self.land.values():
            client.call_async(Land.Request(height=self.p["land_height"], duration=Duration(
                seconds=self.p["land_duration"]).to_msg()))

    def on_timer(self):
        now = self.now()
        if HIGH_LEVEL in self.modes.values() and now - self.last_beat > self.p["mission_timeout"]:
            self.emergency("mission_lost")
        if self.job is not None and not self.job.done.is_set():
            self.check(self.job, now)
        self.publish_state()

    def emergency(self, reason):
        """Land everyone, stop the running goal and stay in EMERGENCY."""
        self.get_logger().error(f"emergency: {reason}; landing every drone")
        self.send_land()
        self.set_modes(EMERGENCY, reason)
        if self.job is not None:
            self.job.finish(False, f"emergency: {reason}")

    def check(self, job, now):
        """Finish the goal when its condition has held long enough, or on timeout."""
        if job.mode == SetMode.Goal.TAKEOFF:
            ok = all(np.linalg.norm(self.hover_error(n)) <= self.p["takeoff_tolerance"] for n in self.names)
            hold, timeout = self.p["settle_time"], self.p["takeoff_timeout"]
        else:
            ok = all(n in self.latest and self.latest[n].pose.position.z <= self.p["land_height"] +
                     self.p["landed_margin"] for n in self.names)
            hold, timeout = self.p["landed_time"], self.p["land_timeout"]
        job.since = held_since(job.since, ok, now)
        if held(job.since, now, hold):
            if job.mode == SetMode.Goal.LAND:
                self.set_modes(IDLE, "landed")
            job.finish(True)
        elif now - job.start > timeout:
            job.finish(False, "timeout")

    def hover_error(self, name):
        """Vector from the drone to its hover point (origin + takeoff_height); large if a pose is missing."""
        if name not in self.latest:
            return np.full(3, np.inf)
        origin = self.latest[(name, "origin")].pose.position
        p = self.latest[name].pose.position
        return np.array([origin.x - p.x, origin.y - p.y, origin.z + self.p["takeoff_height"] - p.z])


def main():
    rclpy.init()
    executor = MultiThreadedExecutor()
    try:
        executor.add_node(CommanderNode())
        executor.spin()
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
