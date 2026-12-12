"""GoalClickNode in-process: a click sets the goal (z = goal_height) and calls /krazy8/next_level only while the mission
waits for a goal (WAIT_GOAL, BETWEEN); at any other time it is ignored. Needs the sourced ROS environment."""

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from krazy8_bringup.goal_click_node import GoalClickNode  # noqa: E402
from rclpy.task import Future  # noqa: E402


@pytest.fixture
def node():
    rclpy.init(args=["--ros-args", "-p", "goal_topic:=/goal/pose", "-p", "goal_height:=1.0"])
    node = GoalClickNode()
    node.sent, node.calls = [], []
    node.pub.publish = node.sent.append
    node.next_level.call_async = lambda request: node.calls.append(request) or Future()
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def click(x, y):
    msg = PoseStamped()
    msg.header.frame_id = "world"
    msg.pose.position.x, msg.pose.position.y = x, y
    msg.pose.orientation.z, msg.pose.orientation.w = 0.6, 0.8  # the arrow's direction: ignored
    return msg


@pytest.mark.parametrize("state", ["WAIT_GOAL", "BETWEEN"])
def test_a_click_while_waiting_sets_the_goal_and_starts_the_level(node, state):
    node.state = state
    node.on_click(click(1.7, 0.2))
    (goal,) = node.sent
    p, q = goal.pose.position, goal.pose.orientation
    assert (p.x, p.y, p.z) == (1.7, 0.2, 1.0) and (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)
    assert goal.header.frame_id == "world" and len(node.calls) == 1


@pytest.mark.parametrize("state", ["IDLE", "PLANNING", "TAKEOFF", "REPLAN", "STREAM", "OUTBOUND", "HOLD", "RETURN",
                                   "LAND", "DONE", "ABORTED"])
def test_a_click_at_any_other_time_is_ignored(node, state):
    node.state = state
    node.on_click(click(1.5, 0.5))
    assert node.sent == [] and node.calls == []
