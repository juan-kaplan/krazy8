"""PlannerNode in-process with a fake /poses, window and goal: the plan starts above the drone's latest still pose
(start) and returns to its first one (home); a drone moved by hand is refused. Needs the sourced ROS environment."""

import threading
import time
from pathlib import Path

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from krazy8_control.commander_node import CommanderNode  # noqa: E402
from krazy8_control.planner_node import PlannerNode  # noqa: E402
from krazy8_control.origin import Origins  # noqa: E402
from krazy8_control.plan_msg import msg_to_plan  # noqa: E402
from krazy8_msgs.msg import Trajectory  # noqa: E402
from krazy8_msgs.srv import Plan  # noqa: E402
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import QoSProfile, QoSReliabilityPolicy  # noqa: E402

CONFIG = Path(__file__).parents[2] / "krazy8_bringup" / "config"
HOME = np.array([-1.8, -1.8, 0.06])  # room_margin 0.10 inside the room, as the sim's first start
BEST_EFFORT = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)


class Rig:
    def __init__(self):
        rclpy.init(
            args=[
                "--ros-args",
                "--params-file",
                str(CONFIG / "common.yaml"),
                "--params-file",
                str(CONFIG / "planner.yaml"),
                "-p",
                "origin_window:=0.3",
            ]
        )
        self.planner = PlannerNode()
        self.fake = rclpy.create_node("fake_inputs")
        self.pose_pub = self.fake.create_publisher(NamedPoseArray, "/poses", BEST_EFFORT)
        self.window_pub = self.fake.create_publisher(PoseStamped, "/krazy8/window", BEST_EFFORT)
        self.goal_pub = self.fake.create_publisher(PoseStamped, "/goal/pose", 10)
        self.client = self.fake.create_client(Plan, "/krazy8/make_plan")
        self.position = HOME.copy()
        self.plans = []
        self.fake.create_subscription(Trajectory, "/krazy8/plan", self.plans.append, 10)
        self.executor = MultiThreadedExecutor(4)
        for n in (self.planner, self.fake):
            self.executor.add_node(n)
        self.fake.create_timer(0.01, self.publish)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def publish(self):
        poses = NamedPoseArray()
        named = NamedPose(name="cf1")
        named.pose.position.x, named.pose.position.y, named.pose.position.z = map(float, self.position)
        poses.poses = [named]
        self.pose_pub.publish(poses)
        window = PoseStamped()
        window.pose.position.z, window.pose.orientation.w = 1.0, 1.0  # wall plane x = 0
        self.window_pub.publish(window)
        goal = PoseStamped()
        goal.pose.position.x, goal.pose.position.z = 1.8, 1.0
        goal.pose.position.y = -1.0
        self.goal_pub.publish(goal)

    def move_to(self, position, landed=True):
        """Put the drone at `position` and wait (10 s at most) for the planner's origin filter: landed, until its start
        is there; in the air (no start), until a whole origin window of its poses is there."""
        self.position = np.array(position, float)
        f = self.planner.origins.filters["cf1"]

        def settled():
            if landed:
                return f.start is not None and np.allclose(f.start, self.position, atol=1e-6)
            samples = list(f.samples)
            return samples[-1][0] - samples[0][0] >= f.window and all(np.allclose(p, self.position) for _, p in samples)

        deadline = time.time() + 10
        while not settled() and time.time() < deadline:
            time.sleep(0.02)

    def plan(self):
        assert self.client.wait_for_service(5.0)
        future = self.client.call_async(Plan.Request(drone_names=["cf1"]))
        deadline = time.time() + 10
        while not future.done() and time.time() < deadline:
            time.sleep(0.02)
        return future.result()

    def close(self):
        self.executor.shutdown()
        self.planner.destroy_node()
        self.fake.destroy_node()
        rclpy.shutdown()


def test_plan_starts_above_the_new_pad_and_returns_to_the_first_one():
    rig = Rig()
    try:
        rig.move_to(HOME)
        first = rig.plan()
        assert first.ok, list(first.violations)
        rig.move_to(HOME + [0, 0, 0.5], landed=False)  # in the air
        rig.move_to(HOME + [0.04, 0.0, 0.0])  # landed 4 cm off
        second = rig.plan()
        assert second.ok, list(second.violations)  # ok: the planner's own check found 0 violations
        deadline = time.time() + 5
        while len(rig.plans) < 2 and time.time() < deadline:
            time.sleep(0.02)
        pos = msg_to_plan(rig.plans[-1]).pos[0]
        assert pos[0] == pytest.approx(HOME + [0.04, 0, 0.52], abs=1e-3)  # starts above the new pad
        assert pos[-1][:2] == pytest.approx(HOME[:2], abs=1e-3)  # ends above the first one
        rig.move_to(HOME + [0.15, 0.0, 0.0])  # moved by hand
        third = rig.plan()
        assert not third.ok and "from its first origin" in third.violations[0]
        assert rig.planner.origins.home("cf1") == pytest.approx(HOME, abs=1e-6)
        assert rig.planner.origins.get("cf1") == pytest.approx(HOME + [0.15, 0, 0], abs=1e-6)
    finally:
        rig.close()


def test_the_commander_hover_point_is_start_based():
    origins = Origins(["cf1"], 1.0, 0.003, 0.15)
    for k in range(150):
        origins.add("cf1", k / 100, HOME)
    for k in range(150):  # landed 4 cm off, still
        origins.add("cf1", 5 + k / 100, HOME + [0.04, 0, 0])
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = HOME[0] + 0.04, HOME[1], HOME[2] + 0.52
    fake = type("C", (), {"latest": {"cf1": pose}, "origins": origins, "p": {"takeoff_height": 0.52}})()
    assert np.linalg.norm(CommanderNode.hover_error(fake, "cf1")) < 1e-9
