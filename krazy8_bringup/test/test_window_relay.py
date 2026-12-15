"""WindowRelay in-process: the clock, the publisher and the logger are replaced, so each case is a list of calls.
Needs the sourced ROS environment."""

import pytest

rclpy = pytest.importorskip("rclpy")
from builtin_interfaces.msg import Time  # noqa: E402
from krazy8_bringup.window_relay import WindowRelay  # noqa: E402
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray  # noqa: E402


class Log:
    def __init__(self):
        self.warnings, self.infos = [], []

    def warning(self, text):
        self.warnings.append(text)

    def info(self, text):
        self.infos.append(text)


@pytest.fixture
def rig():
    rclpy.init(args=["--ros-args", "-p", "poses_topic:=/poses", "-p", "window_topic:=/krazy8/window"])
    relay = WindowRelay()
    relay.clock, relay.sent, relay.log, relay.started = [0.0], [], Log(), 0.0
    relay.now = lambda: relay.clock[0]
    relay.pub = type("Pub", (), {"publish": lambda self, msg: relay.sent.append(msg)})()
    relay.get_logger = lambda: relay.log
    yield relay
    relay.destroy_node()
    rclpy.shutdown()


def poses(*names, sec=5):
    msg = NamedPoseArray()
    msg.header.stamp = Time(sec=sec, nanosec=7)
    for i, name in enumerate(names):
        msg.poses.append(NamedPose(name=name))
        msg.poses[-1].pose.position.x = float(i)
        msg.poses[-1].pose.orientation.w = 1.0
    return msg


def advance(relay, seconds, *names):
    """Each second: /poses with `names` (none: silence), then a check."""
    for _ in range(seconds):
        relay.clock[0] += 1.0
        if names:
            relay.on_poses(poses(*names))
        relay.check()


def test_the_window_body_is_relayed_with_the_mocap_stamp(rig):
    rig.on_poses(poses("cf1", "Ventana1", "cf2"))
    assert len(rig.sent) == 1
    out = rig.sent[0]
    assert out.header.frame_id == "world" and (out.header.stamp.sec, out.header.stamp.nanosec) == (5, 7)
    assert out.pose.position.x == 1.0 and out.pose.orientation.w == 1.0  # the second body
    advance(rig, 10, "cf1", "Ventana1")
    assert rig.log.warnings == []


def test_a_missing_body_warns_once_with_the_names_seen(rig):
    advance(rig, 10, "cf2", "cf1")
    assert (
        len(rig.log.warnings) == 1 and "'Ventana1'" in rig.log.warnings[0] and "['cf1', 'cf2']" in rig.log.warnings[0]
    )
    assert rig.sent == []
    advance(rig, 5, "cf2", "cf1", "Window")  # the names change: a second warning, then quiet
    advance(rig, 5, "cf2", "cf1", "Window")
    assert len(rig.log.warnings) == 2 and "Window" in rig.log.warnings[1]


def test_the_body_coming_back_is_said_and_a_new_loss_warns_again(rig):
    advance(rig, 6, "cf1")
    advance(rig, 2, "cf1", "Ventana1")
    assert len(rig.log.warnings) == 1 and any("is back" in i for i in rig.log.infos)
    advance(rig, 6, "cf1")
    assert len(rig.log.warnings) == 2


def test_poses_stopping_is_said_once_and_so_is_its_return(rig):
    advance(rig, 3, "cf1", "Ventana1")
    advance(rig, 8)  # silence
    assert len(rig.log.warnings) == 1 and "/poses" in rig.log.warnings[0] and "Ventana1" not in rig.log.warnings[0]
    advance(rig, 2, "cf1", "Ventana1")
    assert len(rig.log.warnings) == 1 and any("/poses is back" in i for i in rig.log.infos)


def test_poses_never_seen_warns(rig):
    advance(rig, 5)
    assert len(rig.log.warnings) == 1 and "since the start" in rig.log.warnings[0]
