"""World view: draws the room, the wall with its window, the plan and the drones as RViz markers. It reads only the
shared topics, so it works the same in the sim and in the lab.

Inputs: window_topic (PoseStamped) and poses_topic (NamedPoseArray), both best effort; the latest of each is kept,
/krazy8/plan (krazy8_msgs/Trajectory, reliable, transient local), /krazy8/commander_state (krazy8_msgs/CommanderState,
reliable, transient local): while any drone is EMERGENCY the reason is shown as a big text above the room,
goal_topic (PoseStamped, reliable, volatile and transient local, like the planner): the goal as a sphere,
/krazy8/mission_status (krazy8_msgs/MissionStatus, reliable, transient local): the state and level as a text above the
room ("click 2D Goal Pose" in WAIT_GOAL). On the floor, where a goal may go (x, y): the room minus room_margin, and for
a level of 2 or 3 drones (the mission's level) the smaller box that leaves room for its formation (krazy8_core
formation slots); the planner has the last word.
Topic /krazy8/world_markers (visualization_msgs/MarkerArray), every 1 / publish_rate s. The wall is drawn across
the room's projection on the wall plane (not clipped to the room when the wall is rotated).
Parameters: drone_names, poses_topic, window_topic, room_min, room_max, wall_thickness, window_radius, drone_radius,
window_normal_axis, min_normal_horizontal, room_margin, formation_side, formation_yaw (the planner's values), goal_topic, frame_id, publish_rate, room_color, wall_color,
window_color (r, g, b, a), emergency_color (r, g, b, a), emergency_text_position, emergency_text_height (m), emergency_text_width (characters per line), wall_segments, line_width, plan_labels, plan_colors (r, g, b per label), drone_colors
(r, g, b per drone), drone_alpha, goal_color, goal_size (m, sphere diameter), area_color (r, g, b, a), status_color,
status_text_position, status_text_height (m).
"""

import time
import itertools
import textwrap
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from krazy8_core.formation import slots
from krazy8_core.geometry import horizontal_normal, window_from_pose
from krazy8_msgs.msg import CommanderState, MissionStatus, Trajectory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from .pose_input import PoseInput

D, S, DA, SA, I, B = (
    Parameter.Type.DOUBLE,
    Parameter.Type.STRING,
    Parameter.Type.DOUBLE_ARRAY,
    Parameter.Type.STRING_ARRAY,
    Parameter.Type.INTEGER,
    Parameter.Type.BOOL,
)


EMERGENCY_TEXT_ID = 20  # drones use 10 + i and the plan 100 + k
GOAL_ID, AREA_ID, LEVEL_AREA_ID, STATUS_TEXT_ID = 30, 31, 32, 33


def points(array):
    return [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in array]


def goal_box(room_min, room_max, room_margin, offsets):
    """(lo, hi) x, y of the group centres whose drones at `offsets` (n, 3) all stay room_margin inside the room."""
    offsets = np.asarray(offsets)[:, :2]
    return (
        np.asarray(room_min[:2]) + room_margin - offsets.min(axis=0),
        np.asarray(room_max[:2]) - room_margin - offsets.max(axis=0),
    )


def wall_triangles(u0, u1, v0, v1, radius, segments):
    """Triangles (u, v) of the rectangle [u0, u1] x [v0, v1] with a circular hole of `radius` at the origin.

    Four strips around the circle's bounding square, plus a fan from each corner of the square to its quarter arc.
    """
    r = radius
    rects = [(u0, u1, v0, -r), (u0, u1, r, v1), (u0, -r, -r, r), (r, u1, -r, r)]
    tris = [t for a, b, c, d in rects for t in (((a, c), (b, c), (b, d)), ((a, c), (b, d), (a, d)))]
    for sx, sy in itertools.product((1, -1), repeat=2):
        angles = np.linspace(0, np.pi / 2, segments // 4 + 1)  # the quarter arc, from the u axis to the v axis
        arc = [(sx * r * np.cos(a), sy * r * np.sin(a)) for a in angles]
        tris += [((sx * r, sy * r), arc[k], arc[k + 1]) for k in range(len(arc) - 1)]
    return tris


class WorldViewNode(Node):
    def __init__(self):
        super().__init__("world_view_node")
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
            ("frame_id", S),
            ("publish_rate", D),
            ("room_color", DA),
            ("wall_color", DA),
            ("window_color", DA),
            ("emergency_color", DA),
            ("emergency_text_position", DA),
            ("emergency_text_height", D),
            ("emergency_text_width", I),
            ("wall_segments", I),
            ("line_width", D),
            ("plan_labels", SA),
            ("plan_colors", DA),
            ("drone_colors", DA),
            ("drone_alpha", D),
            ("room_margin", D),
            ("formation_side", D),
            ("formation_yaw", D),
            ("goal_topic", S),
            ("goal_color", DA),
            ("goal_size", D),
            ("area_color", DA),
            ("status_color", DA),
            ("status_text_position", DA),
            ("status_text_height", D),
        ]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        n = len(self.p["drone_names"])
        if len(self.p["drone_colors"]) < 3 * n:
            raise ValueError("drone_colors needs 3 values per drone")
        if self.p["wall_segments"] % 4:
            raise ValueError("wall_segments must be a multiple of 4")
        self.latest = {}  # "window" or a drone name -> latest PoseStamped
        self.plan = None
        self.reason = None  # the commander's reason while a drone is in EMERGENCY, else None
        self.mission = None  # latest MissionStatus
        self.plan_lines = 0  # plan markers drawn last time, so a shorter plan can delete the extra ones
        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            PoseStamped, self.p["window_topic"], lambda msg: self.latest.update({"window": msg}), best_effort
        )
        PoseInput(self, self.p["poses_topic"], self.p["drone_names"], lambda name, msg: self.latest.update({name: msg}))
        self.create_subscription(
            Trajectory,
            "/krazy8/plan",
            lambda msg: setattr(self, "plan", msg),
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.create_subscription(
            CommanderState,
            "/krazy8/commander_state",
            self.on_state,
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        for durability in (QoSDurabilityPolicy.VOLATILE, QoSDurabilityPolicy.TRANSIENT_LOCAL):  # like the planner
            self.create_subscription(
                PoseStamped,
                self.p["goal_topic"],
                lambda msg: self.latest.update({"goal": msg}),
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=durability),
            )
        self.create_subscription(
            MissionStatus,
            "/krazy8/mission_status",
            lambda msg: setattr(self, "mission", msg),
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        self.pub = self.create_publisher(MarkerArray, "/krazy8/world_markers", 1)
        self.create_timer(1.0 / self.p["publish_rate"], self.publish)

    def on_state(self, msg):
        self.reason = msg.reason if CommanderState.EMERGENCY in msg.modes else None

    def marker(self, id_, type_, color, scale=(1.0, 1.0, 1.0)):
        m = Marker(ns="krazy8", id=id_, type=type_)
        m.header.frame_id = self.p["frame_id"]
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b = (float(c) for c in color[:3])
        m.color.a = float(color[3]) if len(color) > 3 else 1.0
        return m

    def publish(self):
        """Draw everything known so far."""
        w = self.p["line_width"]
        lo, hi = np.array(self.p["room_min"]), np.array(self.p["room_max"])
        corners = np.array(list(itertools.product(*zip(lo, hi))))
        room = self.marker(0, Marker.LINE_LIST, self.p["room_color"], (w, 0.0, 0.0))
        room.points = points([c for a, b in itertools.combinations(corners, 2) if np.sum(a != b) == 1 for c in (a, b)])
        markers = [room]
        if "window" in self.latest:
            markers += self.wall_markers(self.latest["window"].pose, corners)
        if self.plan is not None:
            markers += self.plan_markers()
        for i, name in enumerate(self.p["drone_names"]):
            if name in self.latest:
                m = self.marker(
                    10 + i,
                    Marker.SPHERE,
                    [*self.p["drone_colors"][3 * i : 3 * i + 3], self.p["drone_alpha"]],
                    [2 * self.p["drone_radius"]] * 3,
                )
                m.pose.position = self.latest[name].pose.position
                markers.append(m)
        markers.append(self.reason_marker())
        markers += self.goal_markers()
        self.pub.publish(MarkerArray(markers=markers))

    def reason_marker(self):
        """The emergency reason as a big text; a DELETE when there is none, so RViz drops it."""
        if self.reason is None:
            return Marker(ns="krazy8", id=EMERGENCY_TEXT_ID, action=Marker.DELETE)
        m = self.marker(
            EMERGENCY_TEXT_ID,
            Marker.TEXT_VIEW_FACING,
            self.p["emergency_color"],
            (0.0, 0.0, self.p["emergency_text_height"]),
        )
        m.pose.position.x, m.pose.position.y, m.pose.position.z = self.p["emergency_text_position"]
        m.text = "\n".join(
            textwrap.wrap(f"EMERGENCY: {self.reason}", self.p["emergency_text_width"])
        )  # RViz does not wrap
        return m

    def goal_markers(self):
        """The goal, where a goal may go (the room minus room_margin; for 2 or 3 drones the box their formation needs) and
        the mission's state."""
        p, level = self.p, self.mission.level if self.mission is not None else 1
        z = p["room_min"][2] + p["line_width"]  # just above the floor
        markers = []
        formation = SimpleNamespace(formation_side=p["formation_side"], formation_yaw=p["formation_yaw"])
        for id_, n in ((AREA_ID, 1), (LEVEL_AREA_ID, level)):
            if id_ == LEVEL_AREA_ID and n not in (2, 3):
                markers.append(Marker(ns="krazy8", id=id_, action=Marker.DELETE))
                continue
            (x0, y0), (x1, y1) = goal_box(p["room_min"], p["room_max"], p["room_margin"], slots(n, formation))
            m = self.marker(id_, Marker.LINE_STRIP, p["area_color"], (2 * p["line_width"], 0.0, 0.0))
            m.points = points([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z), (x0, y0, z)])
            markers.append(m)
        if "goal" in self.latest:
            m = self.marker(GOAL_ID, Marker.SPHERE, p["goal_color"], [p["goal_size"]] * 3)
            m.pose.position = self.latest["goal"].pose.position
            markers.append(m)
        text = self.marker(
            STATUS_TEXT_ID, Marker.TEXT_VIEW_FACING, p["status_color"], (0.0, 0.0, p["status_text_height"])
        )
        text.pose.position.x, text.pose.position.y, text.pose.position.z = p["status_text_position"]
        state = self.mission.state if self.mission is not None else "no mission status yet"
        text.text = f"{state}, level {level}" + (
            "\nclick 2D Goal Pose" if state == "WAIT_GOAL" else ""
        )  # short: RViz does not wrap
        return markers + [text]

    def wall_markers(self, pose, room_corners):
        """The wall slab with the window hole, and rings on both faces of the hole."""
        q = pose.orientation
        try:
            window = window_from_pose(
                [pose.position.x, pose.position.y, pose.position.z],
                [q.x, q.y, q.z, q.w],
                self.p["window_normal_axis"],
                self.p["min_normal_horizontal"],
            )
        except ValueError as e:
            self.get_logger().warning(f"cannot draw the wall: {e}", throttle_duration_sec=5.0)
            return []
        n = horizontal_normal(window)
        u = np.array([-n[1], n[0], 0.0])  # along the wall, horizontal
        v = np.array([0.0, 0.0, 1.0])
        along = (room_corners - window.center) @ u
        r, t = self.p["window_radius"], self.p["wall_thickness"] / 2
        lo_v, hi_v = (self.p["room_min"][2] - window.center[2], self.p["room_max"][2] - window.center[2])
        tris = wall_triangles(along.min(), along.max(), lo_v, hi_v, r, self.p["wall_segments"])
        wall = self.marker(1, Marker.TRIANGLE_LIST, self.p["wall_color"])
        for side in (1, -1):  # front and back face
            wall.points += points([window.center + a * u + b * v + side * t * n for tri in tris for a, b in tri])
        markers = [wall]
        angles = np.linspace(0, 2 * np.pi, self.p["wall_segments"] + 1)
        for k, side in enumerate((1, -1)):
            ring = self.marker(2 + k, Marker.LINE_STRIP, self.p["window_color"], (2 * self.p["line_width"], 0.0, 0.0))
            ring.points = points([window.center + r * (np.cos(a) * u + np.sin(a) * v) + side * t * n for a in angles])
            markers.append(ring)
        return markers

    def plan_markers(self):
        """One line per drone and per run of equal labels, coloured by label."""
        markers = []
        labels = list(self.plan.labels)
        pos = [[[p.x, p.y, p.z] for p in d.position] for d in self.plan.drones]
        names = list(self.p["plan_labels"])
        for path in pos:
            for label, run in itertools.groupby(range(len(labels)), key=lambda j: labels[j]):
                run = list(run)
                color = self.p["plan_colors"][3 * names.index(label) :][:3] if label in names else [1.0, 1.0, 1.0]
                m = self.marker(100 + len(markers), Marker.LINE_STRIP, color, (self.p["line_width"], 0.0, 0.0))
                m.points = points(path[run[0] : run[-1] + 2])  # one more sample, so neighbouring runs touch
                markers.append(m)
        drawn = len(markers)
        markers += [Marker(ns="krazy8", id=100 + k, action=Marker.DELETE) for k in range(drawn, self.plan_lines)]
        self.plan_lines = drawn
        return markers


def main():
    rclpy.init()
    try:
        rclpy.spin(WorldViewNode())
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
