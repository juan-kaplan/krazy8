"""MissionNode in-process with wait_for_goal (goal:=rviz), driven by hand (no planner, commander or follower): it waits in
WAIT_GOAL, /krazy8/next_level starts the level there, a refused plan goes back to WAIT_GOAL (and stays ABORTED without
wait_for_goal), BETWEEN does not start the next level by itself. Also: ABORTED is final, the late answer of a request
that an emergency cut short changes nothing. Needs the sourced ROS environment."""

from pathlib import Path
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Point  # noqa: E402
from krazy8_control.mission_node import MissionNode  # noqa: E402
from krazy8_msgs.msg import CommanderState  # noqa: E402
from krazy8_msgs.srv import Plan  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

CONFIG = Path(__file__).parents[2] / "krazy8_bringup" / "config"
REFUSED = ["room (cf1,) at t=9.00 s: -0.050"]


def mission(wait_for_goal):
    rclpy.init(
        args=[
            "--ros-args",
            "--params-file",
            str(CONFIG / "common.yaml"),
            "--params-file",
            str(CONFIG / "mission.yaml"),
            "-p",
            "levels:=[1,2]",
            "-p",
            f"wait_for_goal:={str(wait_for_goal).lower()}",
        ]
    )
    node = MissionNode()
    node.commander = CommanderState()  # no drone flying
    node.poses = {n: Point() for n in ("cf1", "cf2")}
    for client in (node.set_mode, node.follow):
        client.server_is_ready = lambda: True
    node.plan.service_is_ready = lambda: True
    node.requests = []
    node.request_plan = lambda starts: (node.requests.append(starts), setattr(node, "busy", True))
    return node


@pytest.fixture
def make():
    nodes = []
    yield lambda wait_for_goal=True: nodes.append(mission(wait_for_goal)) or nodes[-1]
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def answer(node, ok, violations=()):
    node.on_plan(SimpleNamespace(result=lambda: Plan.Response(ok=ok, plan_id=1, violations=list(violations))))


def next_level(node):
    return node.on_next_level(Trigger.Request(), Trigger.Response())


def test_waits_for_a_goal_and_the_click_starts_the_level(make):
    node = make()
    node.tick()
    assert node.state == "WAIT_GOAL" and node.requests == []
    node.tick()
    assert node.state == "WAIT_GOAL" and node.requests == []  # no plan until someone clicks
    assert next_level(node).success and node.state == "PLANNING"
    node.tick()
    assert node.requests == [[]]
    answer(node, True)
    assert node.state == "TAKEOFF"


def test_a_refused_goal_goes_back_to_waiting(make):
    node = make()
    node.tick()
    next_level(node)
    node.tick()
    answer(node, False, REFUSED)
    assert node.state == "WAIT_GOAL" and not node.busy
    answer_again = next_level(node)
    assert answer_again.success and node.state == "PLANNING"


def test_no_pose_yet_is_not_retried_while_waiting_for_a_click(make):
    node = make()
    node.tick()
    next_level(node)
    node.tick()
    answer(node, False, ["no pose yet on /krazy8/window"])
    assert node.state == "WAIT_GOAL"


def test_a_refused_replan_still_aborts(make):
    node = make()
    node.state = "REPLAN"
    answer(node, False, REFUSED)
    assert node.state == "ABORTED"


def test_between_waits_for_the_click(make):
    node = make()
    node.state, node.i, node.entered = "BETWEEN", 1, -100.0  # next_level_wait (3 s) long gone
    node.tick()
    assert node.state == "BETWEEN"
    assert next_level(node).success and node.state == "PLANNING"


def test_without_wait_for_goal_nothing_changes(make):
    node = make(wait_for_goal=False)
    node.tick()
    assert node.state == "PLANNING" and node.requests == [[]]
    assert not next_level(node).success
    answer(node, False, REFUSED)
    assert node.state == "ABORTED"


def late(node, ok, message=""):
    """The answer of a goal that was out when the mission aborted."""
    result = SimpleNamespace(ok=ok, message=message)
    node.on_result(SimpleNamespace(result=lambda: SimpleNamespace(result=result)), "HOLD")


def aborted_by_an_emergency(node, state):
    node.state = state
    node.on_commander(CommanderState(modes=[CommanderState.EMERGENCY], reason="safety: manual landing"))
    assert node.state == "ABORTED"
    node.entered = -1.0  # a second go() would reset it


@pytest.mark.parametrize("ok", [False, True])
def test_the_goal_an_emergency_cut_short_does_not_move_an_aborted_mission(make, ok):
    node = make(wait_for_goal=False)
    aborted_by_an_emergency(node, "OUTBOUND")
    late(node, ok, "emergency: safety: manual landing")  # failed, or finished after all: neither moves it
    assert node.state == "ABORTED" and node.entered == -1.0  # not entered twice, not left


def test_a_late_plan_or_rejected_goal_does_not_move_an_aborted_mission(make):
    node = make(wait_for_goal=False)
    aborted_by_an_emergency(node, "REPLAN")
    answer(node, True)
    node.on_goal(SimpleNamespace(result=lambda: SimpleNamespace(accepted=False)), "HOLD")
    assert node.state == "ABORTED" and node.entered == -1.0
