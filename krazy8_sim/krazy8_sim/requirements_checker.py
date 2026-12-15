"""Requirements checker (sim): watches one whole run and, when the mission reaches DONE or ABORTED, checks what the drones
actually flew against the assignment (krazy8_sim.requirements), prints a table per level, writes a CSV and exits 0 if
every rule passed in every level, 1 otherwise (also 1 on Ctrl-C before the end: the run was not finished).

Topics in: poses_topic (NamedPoseArray, best effort), window_topic (PoseStamped, best effort), goal_topic (PoseStamped,
reliable, volatile and transient local), /krazy8/mission_status, /krazy8/safety_event, /krazy8/commander_state,
/krazy8/plan and /krazy8/follower_status (reliable, transient local). The window and goal of a level are the latest ones
when its plan was accepted (TAKEOFF); ORIGEN is each drone's home as the planner takes it (krazy8_control.origin);
with goal:=rviz a PLANNING refused back to WAIT_GOAL (nobody took off) is no level; the formation phases are the plan's labels at the follower's progress. Times are node time: start it with
use_sim_time when the sim publishes /clock, and before the drones take off (the homes are the first steady poses).
Parameters: every field of krazy8_sim.requirements.Limits, drone_names, poses_topic, window_topic, goal_topic,
origin_window, origin_max_motion, origin_max_height, hold_label, finish_delay (s after DONE or ABORTED, for late
events), out_dir (the CSV goes here; ~ is expanded).
"""

import sys
from dataclasses import fields
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_control.follow import segments
from krazy8_control.origin import Origins
from krazy8_control.plan_msg import msg_to_plan
from krazy8_core.geometry import window_from_pose
from krazy8_msgs.msg import CommanderState, FollowerStatus, MissionStatus, SafetyEvent, Trajectory
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from .requirements import FLYING, Level, Limits, check_level, format_table, write_csv

TYPES = {np.ndarray: Parameter.Type.DOUBLE_ARRAY, str: Parameter.Type.STRING, float: Parameter.Type.DOUBLE}
D, S = Parameter.Type.DOUBLE, Parameter.Type.STRING


def xyz(p):
    return [p.x, p.y, p.z]


class RequirementsChecker(Node):
    def __init__(self):
        super().__init__("requirements_checker")
        for f in fields(Limits):
            self.declare_parameter(f.name, TYPES[f.type])
        values = {f.name: self.get_parameter(f.name).value for f in fields(Limits)}
        self.limits = Limits(
            **dict(
                values, room_min=np.asarray(values["room_min"], float), room_max=np.asarray(values["room_max"], float)
            )
        )
        for name, type_ in [
            ("drone_names", Parameter.Type.STRING_ARRAY),
            ("poses_topic", S),
            ("window_topic", S),
            ("goal_topic", S),
            ("origin_window", D),
            ("origin_max_motion", D),
            ("origin_max_height", D),
            ("hold_label", S),
            ("finish_delay", D),
            ("out_dir", S),
        ]:
            self.declare_parameter(name, type_)
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.names, self.hold_label = list(value("drone_names")), value("hold_label")
        self.origins = Origins(
            self.names, value("origin_window"), value("origin_max_motion"), value("origin_max_height")
        )
        self.out_dir, self.finish_delay = Path(value("out_dir")).expanduser(), value("finish_delay")
        self.levels, self.state, self.label = [], "IDLE", ""
        self.last, self.latest, self.plans = (
            {},
            {},
            {},
        )  # drone -> latest position; "window"/"goal" -> pose; id -> (labels, bounds)
        self.finished, self.exit_code = False, 1

        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(NamedPoseArray, value("poses_topic"), self.on_poses, best_effort)
        self.create_subscription(
            PoseStamped, value("window_topic"), lambda m: self.latest.update(window=m), best_effort
        )
        for durability in (QoSDurabilityPolicy.VOLATILE, QoSDurabilityPolicy.TRANSIENT_LOCAL):  # like the planner
            self.create_subscription(
                PoseStamped,
                value("goal_topic"),
                lambda m: self.latest.update(goal=m),
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=durability),
            )
        self.create_subscription(MissionStatus, "/krazy8/mission_status", self.on_mission, latched)
        self.create_subscription(SafetyEvent, "/krazy8/safety_event", self.on_safety, latched)
        self.create_subscription(CommanderState, "/krazy8/commander_state", self.on_commander, latched)
        self.create_subscription(Trajectory, "/krazy8/plan", self.on_plan, latched)
        self.create_subscription(FollowerStatus, "/krazy8/follower_status", self.on_follower, latched)
        self.get_logger().info("checking: waiting for the mission to reach DONE or ABORTED")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    @property
    def current(self):
        return self.levels[-1] if self.levels and not self.levels[-1].end else None

    def positions(self, level):
        return np.array([self.last.get(n, [np.nan] * 3) for n in level.names])

    def on_poses(self, msg):
        t, got = self.now(), {n.name: xyz(n.pose.position) for n in msg.poses if n.name in self.names}
        self.last.update(got)
        for name, p in got.items():
            self.origins.add(name, t, p)
        level = self.current
        if level is not None and self.state in FLYING:
            level.ts.append(t)
            level.rows.append([got.get(n, [np.nan] * 3) for n in level.names])
            level.states.append(self.state)
            level.labels.append(self.label)

    def on_mission(self, msg):
        t, previous, self.state = self.now(), self.state, msg.state
        level = self.current
        if msg.state == "PLANNING":
            self.levels.append(Level(msg.level, list(msg.drone_names)))
            self.label = ""
        elif level is None and msg.state == "ABORTED":
            self.levels.append(Level(msg.level, list(msg.drone_names)))  # aborted before a level began: still a failure
            level = self.current
        elif msg.state == "WAIT_GOAL" and level is not None and not level.t_start:
            self.levels.pop()  # goal:=rviz: the plan was refused before takeoff, the next click starts the level again
            return
        if level is None:
            return
        if msg.state == "TAKEOFF":  # the plan was accepted: the window, goal and homes it used
            level.t_start = t
            homes = [self.origins.home(n) for n in level.names]
            level.homes = None if any(h is None for h in homes) else np.array(homes)
            if level.homes is None:
                self.get_logger().warning("no home for every drone: the checker started after they left the pad")
            if "goal" in self.latest:
                level.goal = np.array(xyz(self.latest["goal"].pose.position))
            if "window" in self.latest:
                pose, limits = self.latest["window"].pose, self.limits
                try:
                    level.window = window_from_pose(
                        xyz(pose.position),
                        [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                        limits.window_normal_axis,
                        limits.min_normal_horizontal,
                    )
                except ValueError as e:
                    self.get_logger().error(f"window of level {level.level}: {e}")
        elif msg.state == "LAND":
            level.back = self.positions(level)
        elif msg.state in ("BETWEEN", "DONE", "ABORTED"):
            level.end, level.t_end, level.aborted_in = msg.state, t, previous
            level.final = self.positions(level) if msg.state != "ABORTED" else None
        if msg.state in ("DONE", "ABORTED"):
            self.timer = self.create_timer(self.finish_delay, self.finish)

    def on_safety(self, msg):
        if self.levels:
            self.levels[-1].events.append(f"{msg.trigger}: {msg.text}")

    def on_commander(self, msg):
        level = self.levels[-1] if self.levels else None
        if level is not None:
            bad = [n for n, m in zip(msg.drone_names, msg.modes) if m == CommanderState.EMERGENCY and n in level.names]
            level.emergencies = sorted(set(level.emergencies) | set(bad))

    def on_plan(self, msg):
        plan = msg_to_plan(msg)
        try:
            self.plans[msg.plan_id] = (plan.label, segments(plan.label, self.hold_label))
        except ValueError as e:
            self.get_logger().warning(f"plan {msg.plan_id}: {e}")

    def on_follower(self, msg):
        """The plan's label under the follower's progress; between goals the last label stays."""
        if msg.state == FollowerStatus.FOLLOWING and msg.plan_id in self.plans and 1 <= msg.segment <= 3:
            labels, bounds = self.plans[msg.plan_id]
            first, last = bounds[msg.segment - 1]
            self.label = str(labels[int(round(first + min(max(msg.progress, 0.0), 1.0) * (last - first)))])

    def finish(self):
        self.timer.cancel()
        results = [check_level(L, self.limits) for L in self.levels]
        print(format_table(self.levels, results), flush=True)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        path = self.out_dir / f"checks_{datetime.now():%Y%m%d_%H%M%S}.csv"
        write_csv(path, self.levels, results)
        ok = bool(results) and all(r.verdict != "FAIL" for rs in results for r in rs)
        print(f"\nREQUIREMENTS: {'PASS' if ok else 'FAIL'}  (csv: {path})", flush=True)
        self.exit_code, self.finished = 0 if ok else 1, True


def main():
    rclpy.init()
    node = RequirementsChecker()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    if not node.finished:
        level = node.levels[-1].level if node.levels else "-"
        print(
            f"\nNOT FINISHED: the run stopped before DONE or ABORTED (mission state {node.state}, level {level}); "
            "no verdict.",
            flush=True,
        )
    rclpy.try_shutdown()
    sys.exit(node.exit_code)


if __name__ == "__main__":
    main()
