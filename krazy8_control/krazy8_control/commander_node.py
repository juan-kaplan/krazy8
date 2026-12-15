"""Commander: the only node that talks to the drones. It keeps each drone's mode and takes, streams to and lands them
on Crazyswarm2's per-drone services and topics. Modes: IDLE, HIGH_LEVEL, STREAMING, EMERGENCY.

Action /krazy8/set_mode (krazy8_msgs/SetMode) for the goal's drone_names (the others keep their mode and are never
commanded): TAKEOFF (only if those drones are IDLE and each has an origin, its own steady pose on the floor taken before
the first takeoff; with `arm` it first arms them, /<name>/arm, and refuses the takeoff if a service is missing, an answer
does not come within arm_timeout or a call fails, then waits arm_settle: takeoff to origin + takeoff_height, done when each has been
within takeoff_tolerance of its hover point for settle_time), STREAM (only if those drones are HIGH_LEVEL, setpoints
for them arrived within setpoint_timeout and each first position is within takeoff_tolerance of its drone; done at
once) and LAND (to origin z + land_height; done when each has been at z <= origin z + land_height + landed_margin for
landed_time; they go IDLE).
Topic /krazy8/setpoints (krazy8_msgs/Setpoints) in: while STREAMING each one is forwarded to /<name>/cmd_full_state
(crazyflie_interfaces/FullState); no setpoint for setpoint_timeout lands the flying drones and switches every drone to EMERGENCY (reason
setpoints_lost). Leaving STREAMING (LAND or EMERGENCY): stop forwarding, then notify_setpoints_stop, then land when it answers (or after
notify_wait s).
Topic /krazy8/commander_state (krazy8_msgs/CommanderState, reliable, transient local): on every change and every
1 / state_rate s.
Topic /krazy8/safety_event (krazy8_msgs/SafetyEvent, reliable, transient local) in: while flying (HIGH_LEVEL or
STREAMING) or taking off (a TAKEOFF goal running, also while it arms), an event lands the flying drones and switches every
drone to EMERGENCY (reason "safety: <text>"); a takeoff still arming then calls no takeoff. One that arrives otherwise
(for example the latched one after a restart) is logged and ignored.
Topic /krazy8/mission_heartbeat (std_msgs/Empty) in: while flying (HIGH_LEVEL or STREAMING), no heartbeat for
mission_timeout lands the flying drones and switches every drone to EMERGENCY (reason mission_lost), which lasts
until this node restarts.
Topic in: poses_topic (NamedPoseArray, best effort), a body per drone named like it. Services called: /<name>/takeoff, /<name>/land and /<name>/notify_setpoints_stop (crazyflie_interfaces), and with
`arm` /<name>/arm (never disarmed: the firmware disarms by itself after landing).
Parameters: arm (bool), arm_timeout, arm_settle, drone_names, poses_topic, origin_window (s), origin_max_motion, origin_max_height (m: the origin is the mean of
the last origin_window s of poses if they stayed within origin_max_motion and below origin_max_height), takeoff_height, takeoff_duration, takeoff_tolerance,
settle_time, takeoff_timeout, land_height, land_duration, landed_margin, landed_time, land_timeout, state_rate,
mission_timeout, setpoint_timeout, remain_valid_millisecs (of the notify service), notify_wait. All times are in node (sim) time.
The action runs in its own thread; a timer checks it.
"""

import threading
import time

import numpy as np
import rclpy
from crazyflie_interfaces.msg import FullState
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import Pose
from krazy8_msgs.action import SetMode
from krazy8_msgs.msg import CommanderState, SafetyEvent, Setpoints
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Empty

from .hold import held, held_since
from .job import Job
from .landing import land_drone
from .origin import Origins
from .pose_input import PoseInput

B, D, I, S, SA = (
    Parameter.Type.BOOL,
    Parameter.Type.DOUBLE,
    Parameter.Type.INTEGER,
    Parameter.Type.STRING,
    Parameter.Type.STRING_ARRAY,
)
IDLE, HIGH_LEVEL, STREAMING, EMERGENCY = (
    CommanderState.IDLE,
    CommanderState.HIGH_LEVEL,
    CommanderState.STREAMING,
    CommanderState.EMERGENCY,
)


class CommanderNode(Node):
    def __init__(self):
        super().__init__("commander_node")
        params = [
            ("drone_names", SA),
            ("poses_topic", S),
            ("takeoff_height", D),
            ("takeoff_duration", D),
            ("takeoff_tolerance", D),
            ("settle_time", D),
            ("takeoff_timeout", D),
            ("land_height", D),
            ("land_duration", D),
            ("landed_margin", D),
            ("landed_time", D),
            ("land_timeout", D),
            ("state_rate", D),
            ("mission_timeout", D),
            ("setpoint_timeout", D),
            ("remain_valid_millisecs", I),
            ("notify_wait", D),
            ("origin_window", D),
            ("origin_max_motion", D),
            ("origin_max_height", D),
            ("arm", B),
            ("arm_timeout", D),
            ("arm_settle", D),
        ]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.names = self.p["drone_names"]
        self.modes = {n: IDLE for n in self.names}
        self.reason = ""
        self.job = None
        self.lock = threading.Lock()  # forwarding a setpoint vs leaving STREAMING; a takeoff vs an emergency
        self.setpoints, self.setpoints_at = None, 0.0  # latest Setpoints and when it arrived
        self.latest = {}  # drone name -> latest pose
        self.origins = Origins(
            self.names, self.p["origin_window"], self.p["origin_max_motion"], self.p["origin_max_height"]
        )  # the pose of each drone on the floor before its first takeoff
        PoseInput(self, self.p["poses_topic"], self.names, self.on_pose)
        self.last_beat = self.now()
        self.create_subscription(
            Empty, "/krazy8/mission_heartbeat", lambda _: setattr(self, "last_beat", self.now()), 10
        )
        self.create_subscription(Setpoints, "/krazy8/setpoints", self.on_setpoints, 10)
        self.create_subscription(
            SafetyEvent,
            "/krazy8/safety_event",
            self.on_safety_event,
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.full_state = {n: self.create_publisher(FullState, f"/{n}/cmd_full_state", 10) for n in self.names}
        self.takeoff = {n: self.create_client(Takeoff, f"/{n}/takeoff") for n in self.names}
        self.land = {n: self.create_client(Land, f"/{n}/land") for n in self.names}
        self.notify = {n: self.create_client(NotifySetpointsStop, f"/{n}/notify_setpoints_stop") for n in self.names}
        self.arm = {n: self.create_client(Arm, f"/{n}/arm") for n in self.names} if self.p["arm"] else {}
        self.state_pub = self.create_publisher(
            CommanderState,
            "/krazy8/commander_state",
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.action = ActionServer(
            self,
            SetMode,
            "/krazy8/set_mode",
            self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=ReentrantCallbackGroup(),
        )  # execute blocks; the timer must run
        self.create_timer(1.0 / self.p["state_rate"], self.on_timer)
        self.publish_state()

    def now(self):
        """Node time in seconds (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds / 1e9

    def on_pose(self, name, msg):
        self.latest[name] = msg
        p = msg.pose.position
        self.origins.add(name, self.now(), [p.x, p.y, p.z])

    def set_modes(self, mode, reason, names):
        self.modes.update({n: mode for n in names})
        self.reason = reason
        self.get_logger().info(f"modes -> {mode} ({reason})")
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(
            CommanderState(drone_names=list(self.names), modes=[self.modes[n] for n in self.names], reason=self.reason)
        )

    def on_goal(self, goal):
        busy = self.job is not None and not self.job.done.is_set()
        return GoalResponse.REJECT if busy else GoalResponse.ACCEPT

    def execute(self, goal_handle):
        """Start the goal's commands, wait for the timer to finish it, report."""
        self.job = job = Job(goal_handle.request.mode, self.now())
        job.drones = list(goal_handle.request.drone_names)
        if EMERGENCY in self.modes.values():
            job.finish(False, "emergency")
        elif not job.drones or not set(job.drones) <= set(self.names):
            job.finish(False, f"unknown drones {job.drones}")
        elif job.mode == SetMode.Goal.TAKEOFF:
            self.start_takeoff(job)
        elif job.mode == SetMode.Goal.STREAM:
            self.start_stream(job)
        elif job.mode == SetMode.Goal.LAND:
            self.send_land(job.drones)
        else:
            job.finish(False, f"unknown mode {job.mode}")
        while not job.done.wait(1.0) and rclpy.ok():  # wake up to notice a shutdown
            pass
        job.finish(False, "shutdown")  # no effect if the goal already ended
        if rclpy.ok():  # after Ctrl-C the goal cannot be reported
            (goal_handle.succeed if job.ok else goal_handle.abort)()
        return SetMode.Result(ok=job.ok, message=job.message)

    def start_takeoff(self, job):
        if any(self.modes[n] != IDLE for n in job.drones):
            return job.finish(False, "takeoff needs every drone of the goal IDLE")
        missing = [n for n in job.drones if n not in self.latest or self.origins.get(n) is None]
        not_ready = [n for n in job.drones if not self.takeoff[n].service_is_ready()]
        if missing or not_ready:
            return job.finish(
                False,
                f"no pose or steady origin yet (moving, in the air or no pose): {missing}; "
                f"no takeoff service yet: {not_ready}",
            )
        heights = {n: self.origins.get(n)[2] + self.p["takeoff_height"] for n in job.drones}  # absolute, from its start
        refused = self.arm_drones(job) if self.p["arm"] else None
        if refused:
            return job.finish(False, f"takeoff refused, {refused}")
        with self.lock:  # an emergency in the meantime waits, then sees these drones HIGH_LEVEL and lands them
            if job.done.is_set():
                return  # an emergency (a safety event) ended it while arming: no takeoff
            for n in job.drones:
                self.takeoff[n].call_async(
                    Takeoff.Request(height=heights[n], duration=Duration(seconds=self.p["takeoff_duration"]).to_msg())
                )
            self.set_modes(HIGH_LEVEL, "takeoff", job.drones)

    def arm_drones(self, job):
        """Arm the job's drones and wait arm_settle (the server answers once the request is sent, not once the drone is
        armed; the wait ends early if the job ends). None if every one answered within arm_timeout, else why not. Runs
        in the action's thread."""
        names, end = job.drones, self.now() + self.p["arm_timeout"]
        if not self.wait_until(lambda: all(self.arm[n].service_is_ready() for n in names), end):
            return f"no arm service: {[n for n in names if not self.arm[n].service_is_ready()]}"
        self.get_logger().info(f"arming {names}")
        calls = {n: self.arm[n].call_async(Arm.Request(arm=True)) for n in names}
        if not self.wait_until(lambda: all(c.done() for c in calls.values()), end):
            return f"no arm answer within arm_timeout: {[n for n, c in calls.items() if not c.done()]}"
        failed = [n for n, c in calls.items() if c.exception() is not None]
        if failed:
            return f"arm failed: {failed}"
        if not self.wait_until(job.done.is_set, self.now() + self.p["arm_settle"]):  # not ended by an emergency
            self.get_logger().info(f"armed {names}")
        return None

    def wait_until(self, condition, end):
        """Wait until condition() holds or node time reaches `end`; whether it holds."""
        while not condition() and self.now() < end and rclpy.ok():
            time.sleep(0.01)
        return condition()

    def start_stream(self, job):
        sp = self.setpoints
        if any(self.modes[n] != HIGH_LEVEL for n in job.drones):
            return job.finish(False, "stream needs every drone of the goal HIGH_LEVEL")
        if (
            sp is None
            or self.now() - self.setpoints_at > self.p["setpoint_timeout"]
            or not set(job.drones) <= set(sp.drone_names)
        ):
            return job.finish(False, "no fresh setpoints for every drone of the goal")
        for name in job.drones:
            first = self.setpoint_position(sp, list(sp.drone_names).index(name))
            if name not in self.latest or np.linalg.norm(first - self.measured(name)) > self.p["takeoff_tolerance"]:
                return job.finish(False, f"first setpoint of {name} is not where the drone is")
        self.setpoints_at = self.now()  # the watchdog counts from here
        self.set_modes(STREAMING, "stream", job.drones)
        job.finish(True)

    @staticmethod
    def setpoint_position(sp, i):
        return np.array([sp.position[i].x, sp.position[i].y, sp.position[i].z])

    def measured(self, name):
        p = self.latest[name].pose.position
        return np.array([p.x, p.y, p.z])

    def on_setpoints(self, sp):
        """Keep the latest; forward it to the drones while STREAMING."""
        self.setpoints, self.setpoints_at = sp, self.now()
        with self.lock:
            if STREAMING not in self.modes.values():
                return
            for i, name in enumerate(sp.drone_names):
                if name in self.full_state:
                    msg = FullState(header=sp.header, pose=Pose(position=sp.position[i]))
                    msg.twist.linear, msg.acc = sp.velocity[i], sp.acceleration[i]
                    self.full_state[name].publish(msg)

    def send_land(self, names):
        """Land these drones, on their origin. Leaving STREAMING: stop forwarding setpoints, notify, then land."""
        with self.lock:
            streaming = [n for n in names if self.modes[n] == STREAMING]
            if streaming:
                self.set_modes(HIGH_LEVEL, "streaming stopped", streaming)
        for n in names:
            origin = self.origins.home(n)
            land_drone(
                self,
                self.land[n],
                self.notify[n] if n in streaming else None,
                (0.0 if origin is None else origin[2]) + self.p["land_height"],
                self.p["land_duration"],
                self.p["remain_valid_millisecs"],
                self.p["notify_wait"],
            )

    def on_timer(self):
        now = self.now()
        flying = HIGH_LEVEL in self.modes.values() or STREAMING in self.modes.values()
        if flying and now - self.last_beat > self.p["mission_timeout"]:
            self.emergency("mission_lost")
        elif STREAMING in self.modes.values() and now - self.setpoints_at > self.p["setpoint_timeout"]:
            self.emergency("setpoints_lost")
        if self.job is not None and not self.job.done.is_set():
            self.check(self.job, now)
        self.publish_state()

    def on_safety_event(self, event):
        taking_off = self.job is not None and not self.job.done.is_set() and self.job.mode == SetMode.Goal.TAKEOFF
        if taking_off or HIGH_LEVEL in self.modes.values() or STREAMING in self.modes.values():
            self.emergency(f"safety: {event.text}")
        else:
            self.get_logger().info(f"safety event ignored, not flying: {event.text}")

    def emergency(self, reason):
        """Land the flying drones, stop the running goal and stay in EMERGENCY (every drone)."""
        with (
            self.lock
        ):  # a takeoff in its locked section either finishes first (its drones are flying here) or sees done
            flying = [n for n in self.names if self.modes[n] in (HIGH_LEVEL, STREAMING)]
            if self.job is not None:
                self.job.finish(False, f"emergency: {reason}")
        self.get_logger().error(f"emergency: {reason}; landing {flying}")
        self.send_land(flying)  # takes the lock again
        self.set_modes(EMERGENCY, reason, self.names)

    def check(self, job, now):
        """Finish the goal when its condition has held long enough, or on timeout."""
        if job.mode == SetMode.Goal.TAKEOFF:
            ok = all(np.linalg.norm(self.hover_error(n)) <= self.p["takeoff_tolerance"] for n in job.drones)
            hold, timeout = self.p["settle_time"], self.p["takeoff_timeout"]
        else:
            ok = all(
                n in self.latest
                and self.origins.home(n) is not None
                and self.latest[n].pose.position.z
                <= self.origins.home(n)[2] + self.p["land_height"] + self.p["landed_margin"]
                for n in job.drones
            )
            hold, timeout = self.p["landed_time"], self.p["land_timeout"]
        job.since = held_since(job.since, ok, now)
        if held(job.since, now, hold):
            if job.mode == SetMode.Goal.LAND:
                self.set_modes(IDLE, "landed", job.drones)
            job.finish(True)
        elif now - job.start > timeout:
            job.finish(False, "timeout")

    def hover_error(self, name):
        """Vector from the drone to its hover point (its start + takeoff_height); large if a pose is missing."""
        if name not in self.latest:
            return np.full(3, np.inf)
        origin, p = self.origins.get(name), self.latest[name].pose.position
        if origin is None:
            return np.full(3, np.inf)
        return np.array([origin[0] - p.x, origin[1] - p.y, origin[2] + self.p["takeoff_height"] - p.z])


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
        try:
            rclpy.try_shutdown()  # Ctrl-C may have shut the context down in another thread already
        except RuntimeError:
            pass  # rclpy's own check races with that thread: it is shut down either way


if __name__ == "__main__":
    main()
