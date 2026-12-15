"""CommanderNode's takeoff with `arm`, in-process against a fake Crazyswarm2 server node (real /<name>/arm and
/<name>/takeoff services that record each call): with arm the level's drones are armed, and only then take off; a
missing arm service or one that never answers refuses the takeoff and calls no takeoff; without arm nothing is armed; a
safety event during the arm wait (the drones still IDLE) ends the takeoff in EMERGENCY and calls no takeoff; an
emergency while the takeoff holds the lock waits for it and lands its drones. Needs the sourced ROS environment."""

import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
from crazyflie_interfaces.srv import Arm, Takeoff  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from krazy8_control.commander_node import CommanderNode  # noqa: E402
from krazy8_control.job import Job  # noqa: E402
from krazy8_msgs.action import SetMode  # noqa: E402
from krazy8_msgs.msg import CommanderState, SafetyEvent  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy  # noqa: E402

CONFIG = Path(__file__).parents[2] / "krazy8_bringup" / "config"
DRONES = ["cf1", "cf2", "cf3"]  # common.yaml; the level flies cf1 and cf2
IDLE, HIGH_LEVEL, EMERGENCY = CommanderState.IDLE, CommanderState.HIGH_LEVEL, CommanderState.EMERGENCY


class FakeServer(Node):
    """Crazyswarm2's per-drone services; `calls` is every call in the order it arrived, as (service, drone)."""

    def __init__(self, arm=True, arm_answers=True, safety_event_on_arm=False):
        super().__init__("fake_server")
        self.calls, group = [], ReentrantCallbackGroup()
        self.safety_event_on_arm = safety_event_on_arm  # a manual landing (as the lab sheet's) the moment cf1 is armed
        self.safety = self.create_publisher(
            SafetyEvent,
            "/krazy8/safety_event",
            QoSProfile(
                depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
            ),
        )
        for n in DRONES:
            self.create_service(Takeoff, f"/{n}/takeoff", self.recorder("takeoff", n), callback_group=group)
            if arm:
                self.create_service(Arm, f"/{n}/arm", self.recorder("arm", n, arm_answers), callback_group=group)

    def recorder(self, service, name, answers=True):
        def callback(request, response):
            self.calls.append((service, name))
            if service == "arm" and name == "cf1" and self.safety_event_on_arm:
                self.safety.publish(SafetyEvent(trigger="manual", text="manual landing"))
            if not answers:
                time.sleep(2.0)  # longer than arm_timeout
            return response

        return callback


@pytest.fixture
def fly(tmp_path):
    """fly(arm, server): a commander with arm on or off next to `server`; asks for a takeoff of cf1 and cf2 and
    returns the finished-or-running job and the server's calls."""
    executors = []

    def run(arm, server, arm_settle=0.1):
        params = tmp_path / "commander_test.yaml"
        params.write_text(
            f"commander_node:\n  ros__parameters:\n    arm: {str(arm).lower()}\n"
            f"    arm_timeout: 0.5\n    arm_settle: {arm_settle}\n    takeoff_height: 0.52\n"
        )
        rclpy.init(
            args=[
                "--ros-args",
                "--params-file",
                str(CONFIG / "common.yaml"),
                "--params-file",
                str(CONFIG / "commander.yaml"),
                "--params-file",
                str(params),
            ]
        )
        node = FakeServer(**server)
        commander = CommanderNode()
        executor = MultiThreadedExecutor()
        executors.append((executor, [commander, node]))
        for n in executors[-1][1]:
            executor.add_node(n)
        threading.Thread(target=executor.spin, daemon=True).start()
        for n in DRONES:
            commander.latest[n] = PoseStamped()
            assert commander.takeoff[n].wait_for_service(timeout_sec=5.0)
        commander.origins.get = lambda name: [0.0, 0.0, 0.0]  # a steady origin on the floor
        job = Job(SetMode.Goal.TAKEOFF, commander.now())
        job.drones = ["cf1", "cf2"]
        commander.job = job  # as execute() does
        commander.start_takeoff(job)
        time.sleep(0.3)  # let the takeoff calls arrive
        return commander, job, node.calls

    yield run
    for executor, nodes in executors:
        executor.shutdown()
        for n in nodes:
            n.destroy_node()
    rclpy.try_shutdown()


def test_arm_arms_the_level_drones_before_any_takeoff(fly):
    commander, job, calls = fly(True, {})
    assert not job.done.is_set()  # the takeoff is running
    assert sorted(calls[:2]) == [("arm", "cf1"), ("arm", "cf2")]
    assert sorted(calls[2:]) == [("takeoff", "cf1"), ("takeoff", "cf2")]  # cf3 is never armed nor asked
    assert commander.modes == {"cf1": HIGH_LEVEL, "cf2": HIGH_LEVEL, "cf3": IDLE}


def test_no_arm_service_refuses_the_takeoff(fly):
    commander, job, calls = fly(True, {"arm": False})
    assert job.done.is_set() and not job.ok and "no arm service: ['cf1', 'cf2']" in job.message
    assert calls == [] and set(commander.modes.values()) == {IDLE}


def test_an_arm_that_never_answers_refuses_the_takeoff(fly):
    commander, job, calls = fly(True, {"arm_answers": False})
    assert job.done.is_set() and not job.ok and "no arm answer within arm_timeout" in job.message
    assert all(service == "arm" for service, _ in calls) and set(commander.modes.values()) == {IDLE}


def test_without_arm_nothing_is_armed(fly):
    commander, job, calls = fly(False, {})
    assert commander.arm == {} and not job.done.is_set()
    assert sorted(calls) == [("takeoff", "cf1"), ("takeoff", "cf2")]


def test_a_safety_event_while_arming_stops_the_takeoff(fly):
    commander, job, calls = fly(True, {"safety_event_on_arm": True}, arm_settle=1.0)  # the event arrives in the wait
    assert job.done.is_set() and not job.ok and job.message == "emergency: safety: manual landing"
    assert all(service == "arm" for service, _ in calls)  # no takeoff call
    assert set(commander.modes.values()) == {EMERGENCY}


@pytest.fixture
def commander(tmp_path):
    params = tmp_path / "commander_test.yaml"
    params.write_text("commander_node:\n  ros__parameters:\n    arm: true\n    takeoff_height: 0.52\n")
    rclpy.init(
        args=[
            "--ros-args",
            "--params-file",
            str(CONFIG / "common.yaml"),
            "--params-file",
            str(CONFIG / "commander.yaml"),
            "--params-file",
            str(params),
        ]
    )
    node = CommanderNode()
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def test_an_emergency_during_the_locked_takeoff_lands_its_drones(commander):
    landed = []
    commander.send_land = lambda names: landed.append(list(names))
    commander.job = job = Job(SetMode.Goal.TAKEOFF, commander.now())
    job.drones = ["cf1", "cf2"]
    commander.lock.acquire()  # start_takeoff's locked section: job.done was not set, the takeoffs are being called
    emergency = threading.Thread(target=commander.emergency, args=("safety: manual landing",))
    emergency.start()
    emergency.join(0.3)
    assert emergency.is_alive() and landed == [] and not job.done.is_set()  # it waits for the takeoff
    commander.set_modes(HIGH_LEVEL, "takeoff", job.drones)  # the end of that section
    commander.lock.release()
    emergency.join(2.0)
    assert landed == [["cf1", "cf2"]]  # the drones that just took off are landed
    assert set(commander.modes.values()) == {EMERGENCY} and job.message == "emergency: safety: manual landing"
