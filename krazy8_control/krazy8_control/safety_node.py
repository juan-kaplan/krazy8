"""Safety: watches every flight and asks for an emergency landing when something goes wrong. It only reads; the
commander lands the drones, except when the commander itself is gone (below).

Only the drones the commander has in HIGH_LEVEL or STREAMING are checked (the ones in a level; the parked ones may sit
outside the mocap view): separation is between flying drones only, pose_lost only for flying drones.
Topics in: poses_topic (NamedPoseArray) and window_topic (PoseStamped), both best effort, /krazy8/setpoints
(krazy8_msgs/Setpoints), /krazy8/commander_state (krazy8_msgs/CommanderState, reliable, transient local).
Topic /krazy8/safety_event (krazy8_msgs/SafetyEvent, reliable, transient local): the first trigger that fires, once per
flight; the commander lands every drone. Triggers (safety.py), each with a check_* flag: wall (a drone's body touches the
wall), room (a drone's centre outside the room), pose_lost (no pose from a drone for pose_timeout), separation (two
drones closer than min_separation), tracking (a drone farther than max_tracking_error from its latest setpoint, only
while STREAMING) and tilt (a drone tilted more than max_tilt). Armed only while a drone is HIGH_LEVEL or STREAMING.
Commander lost: no commander state for commander_timeout while the last one had a drone flying. As a last resort,
once, this node calls /<name>/land (land_height, land_duration) on every drone and, if they were streaming,
/<name>/notify_setpoints_stop (remain_valid_millisecs): the commander's order. Without it a hovering drone would
never land and a streaming one would fall when the firmware cuts the motors.
Services called: /<name>/land and /<name>/notify_setpoints_stop (crazyflie_interfaces).
Parameters: drone_names, poses_topic, window_topic, room_min, room_max, wall_thickness, window_radius, drone_radius,
window_normal_axis, min_normal_horizontal (the planner's values), check_rate, check_wall, check_room, check_pose_lost,
check_separation, check_tracking, check_tilt, wall_margin, room_margin, pose_timeout, min_separation,
max_tracking_error, max_tilt, tilt_debounce (s over max_tilt before it fires), commander_timeout, origin_window,
origin_max_motion, origin_max_height (the origin of a drone, as the commander takes it: where it lands), land_height,
land_duration, remain_valid_millisecs, notify_wait (the commander's).
All times are in node (sim) time.
"""

import time
import numpy as np
import rclpy
from crazyflie_interfaces.srv import Land, NotifySetpointsStop
from geometry_msgs.msg import PoseStamped
from krazy8_core.geometry import window_from_pose
from krazy8_msgs.msg import CommanderState, SafetyEvent, Setpoints
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from . import safety
from .hold import held, held_since
from .landing import land_drone
from .origin import Origins
from .pose_input import PoseInput

D, S, DA, SA, I, B = (
    Parameter.Type.DOUBLE,
    Parameter.Type.STRING,
    Parameter.Type.DOUBLE_ARRAY,
    Parameter.Type.STRING_ARRAY,
    Parameter.Type.INTEGER,
    Parameter.Type.BOOL,
)
HIGH_LEVEL, STREAMING = CommanderState.HIGH_LEVEL, CommanderState.STREAMING
WHAT = {
    "wall": "hit the wall",
    "room": "left the room",
    "pose_lost": "has no pose",
    "separation": "too close",
    "tracking": "far from its setpoint",
    "tilt": "tilted too much",
}


class SafetyNode(Node):
    def __init__(self):
        super().__init__("safety_node")
        params = [
            ("drone_names", SA),
            ("poses_topic", S),
            ("window_topic", S),
            ("room_min", DA),
            ("room_max", DA),
            ("wall_thickness", D),
            ("window_radius", D),
            ("drone_radius", D),
            ("window_normal_axis", S),
            ("min_normal_horizontal", D),
            ("check_rate", D),
            ("check_wall", B),
            ("check_room", B),
            ("check_pose_lost", B),
            ("check_separation", B),
            ("check_tracking", B),
            ("check_tilt", B),
            ("wall_margin", D),
            ("room_margin", D),
            ("pose_timeout", D),
            ("min_separation", D),
            ("max_tracking_error", D),
            ("max_tilt", D),
            ("commander_timeout", D),
            ("land_height", D),
            ("land_duration", D),
            ("remain_valid_millisecs", I),
            ("notify_wait", D),
            ("tilt_debounce", D),
            ("origin_window", D),
            ("origin_max_motion", D),
            ("origin_max_height", D),
        ]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.names = self.p["drone_names"]
        start = self.now()
        self.poses = {n: None for n in self.names}  # latest PoseStamped
        self.pose_at = {n: start for n in self.names}  # when it arrived: a drone that never sends one is lost too
        self.window = None  # latest window PoseStamped
        self.origins = Origins(
            self.names, self.p["origin_window"], self.p["origin_max_motion"], self.p["origin_max_height"]
        )  # the floor each drone took off from: where its landing goes
        self.tilt_since = {}  # drone name -> node time its tilt went over the limit (it stays while it is over)
        self.setpoints = {}  # drone name -> latest streamed position
        self.state, self.state_at = None, start  # latest CommanderState and when it arrived
        self.fired = False  # an event went out in this flight
        self.landed_alone = False  # the commander-lost backup has run
        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        PoseInput(self, self.p["poses_topic"], self.names, self.on_pose)
        self.create_subscription(
            PoseStamped, self.p["window_topic"], lambda msg: setattr(self, "window", msg), best_effort
        )
        self.create_subscription(Setpoints, "/krazy8/setpoints", self.on_setpoints, 10)
        latched = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(CommanderState, "/krazy8/commander_state", self.on_state, latched)
        self.event_pub = self.create_publisher(SafetyEvent, "/krazy8/safety_event", latched)
        self.land = {n: self.create_client(Land, f"/{n}/land") for n in self.names}
        self.notify = {n: self.create_client(NotifySetpointsStop, f"/{n}/notify_setpoints_stop") for n in self.names}
        self.create_timer(1.0 / self.p["check_rate"], self.on_timer)

    def now(self):
        """Node time in seconds (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds / 1e9

    def on_pose(self, name, msg):
        self.poses[name], self.pose_at[name] = msg, self.now()
        p = msg.pose.position
        self.origins.add(name, self.pose_at[name], [p.x, p.y, p.z])

    def on_setpoints(self, sp):
        for i, name in enumerate(sp.drone_names):
            self.setpoints[name] = [sp.position[i].x, sp.position[i].y, sp.position[i].z]

    def on_state(self, msg):
        self.state, self.state_at, self.landed_alone = msg, self.now(), False

    def flying(self, mode=None):
        """The latest commander state has a drone in `mode` (HIGH_LEVEL or STREAMING if none given)."""
        wanted = (mode,) if mode else (HIGH_LEVEL, STREAMING)
        return self.state is not None and any(m in wanted for m in self.state.modes)

    def on_timer(self):
        now = self.now()
        if now - self.state_at > self.p["commander_timeout"]:
            if self.flying() and not self.landed_alone:
                self.land_alone()
            return  # nobody to tell
        if not self.flying():
            self.fired = False  # the next flight may fire again
            self.tilt_since.clear()
        elif not self.fired:
            hit = self.find(now)
            if hit is not None:
                self.fire(*hit)

    def flying_names(self):
        """The drones the latest commander state has in HIGH_LEVEL or STREAMING."""
        if self.state is None:
            return []
        return [n for n, m in zip(self.state.drone_names, self.state.modes) if m in (HIGH_LEVEL, STREAMING)]

    def find(self, now):
        """The first trigger that fires, as (trigger, names of the drones involved, value, limit), or None."""
        p = self.p
        names = self.flying_names()
        n = len(names)
        points = np.full((n, 3), np.nan)  # a drone with no pose yet is NaN: only pose_lost sees it
        quats = np.full((n, 4), np.nan)
        for i, name in enumerate(names):
            if self.poses[name] is not None:
                a, q = self.poses[name].pose.position, self.poses[name].pose.orientation
                points[i], quats[i] = [a.x, a.y, a.z], [q.x, q.y, q.z, q.w]
        checks = {
            "pose_lost": lambda: safety.pose_lost(np.array([now - self.pose_at[m] for m in names]), p["pose_timeout"]),
            "room": lambda: safety.left_room(points, p["room_min"], p["room_max"], p["room_margin"]),
            "wall": lambda: self.wall(points),
            "separation": lambda: safety.too_close(points, p["min_separation"]),
            "tracking": lambda: self.tracking(points, names),
            "tilt": lambda: self.tilt(quats, names, now),
        }
        for trigger, check in checks.items():
            hit = check() if p[f"check_{trigger}"] else None
            if hit is not None:
                return trigger, [names[i] for i in hit[0]], hit[1], hit[2]
        return None

    def wall(self, points):
        if self.window is None:
            return None
        q, c = self.window.pose.orientation, self.window.pose.position
        try:
            window = window_from_pose(
                [c.x, c.y, c.z], [q.x, q.y, q.z, q.w], self.p["window_normal_axis"], self.p["min_normal_horizontal"]
            )
        except ValueError as e:
            self.get_logger().warning(f"cannot check the wall: {e}", throttle_duration_sec=5.0)
            return None
        return safety.wall_hit(
            points,
            window,
            self.p["wall_thickness"] / 2,
            self.p["window_radius"],
            self.p["drone_radius"],
            self.p["wall_margin"],
        )

    def tilt(self, quats, names, now):
        """Over max_tilt for tilt_debounce s: the mocap's attitude glitches (4 samples of 160 degrees in 0.05 s) must not land us."""
        hit = safety.tilt(quats, self.p["max_tilt"])
        over = set() if hit is None else set(hit[0])
        for i, name in enumerate(names):
            self.tilt_since[name] = held_since(self.tilt_since.get(name), i in over, now)
        stuck = [i for i, name in enumerate(names) if held(self.tilt_since[name], now, self.p["tilt_debounce"])]
        return (np.array(stuck), hit[1], hit[2]) if stuck else None

    def tracking(self, points, names):
        """Measured positions against the latest setpoints; only while a drone is STREAMING."""
        if not self.flying(STREAMING):
            return None
        setpoints = np.array([self.setpoints.get(n, [np.nan] * 3) for n in names])
        return safety.tracking_error(points, setpoints, self.p["max_tracking_error"])

    def fire(self, trigger, names, value, limit):
        text = f"{', '.join(names)} {WHAT[trigger]} ({value:.3f}, limit {limit:.3f})"
        self.get_logger().error(f"safety: {trigger}: {text}")
        msg = SafetyEvent(trigger=trigger, drone_names=names, value=value, limit=limit, text=text)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.event_pub.publish(msg)
        self.fired = True

    def land_alone(self):
        """The commander is gone: land every drone ourselves, in the commander's order."""
        self.get_logger().error(
            f"safety: no commander state for {self.p['commander_timeout']} s while a drone "
            f"flies; landing the flying drones without it"
        )
        streaming = [n for n, m in zip(self.state.drone_names, self.state.modes) if m == STREAMING]
        for n in self.flying_names():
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
        self.landed_alone = True


def main():
    rclpy.init()
    try:
        rclpy.spin(SafetyNode())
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
