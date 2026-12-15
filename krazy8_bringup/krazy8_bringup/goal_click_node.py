"""Goal click (goal:=rviz): RViz's 2D Goal Pose sets OBJETIVO and starts the level. real.launch.py starts it instead of
goal_node and sets the mission's wait_for_goal.

A click (geometry_msgs/PoseStamped on click_topic, RViz's /goal_pose) counts only while the mission waits for a goal
(WAIT_GOAL before a level, or BETWEEN): the goal (x, y of the click, z = goal_height, orientation identity: the arrow's
direction is ignored) goes out on goal_topic (reliable, transient local, like goal_node), then /krazy8/next_level is
called. At any other time the click is ignored with a log line, so the goal of a level that is planning or flying never
changes (the planner plans twice per level from its latest goal).
Topic in: /krazy8/mission_status (krazy8_msgs/MissionStatus, reliable, transient local).
Parameters: goal_topic, click_topic, goal_height (m), frame_id."""

import time
import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.msg import MissionStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_srvs.srv import Trigger

WAITING = ("WAIT_GOAL", "BETWEEN")  # mission states in which a click sets the goal and starts the level


def goal_from_click(click, height, frame_id):
    """The goal of a click: its x, y at `height`, orientation identity."""
    goal = PoseStamped()
    goal.header.stamp = click.header.stamp
    goal.header.frame_id = frame_id
    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = (
        click.pose.position.x,
        click.pose.position.y,
        height,
    )
    goal.pose.orientation.w = 1.0
    return goal


class GoalClickNode(Node):
    def __init__(self):
        super().__init__("goal_click_node")
        self.declare_parameter("goal_topic", Parameter.Type.STRING)
        self.declare_parameter("click_topic", "/goal_pose")
        self.declare_parameter("goal_height", Parameter.Type.DOUBLE)
        self.declare_parameter("frame_id", "world")
        value = lambda name: self.get_parameter(name).value  # noqa: E731
        self.height, self.frame_id = value("goal_height"), value("frame_id")
        self.state = "IDLE"  # the mission's latest state
        latched = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.pub = self.create_publisher(PoseStamped, value("goal_topic"), latched)
        self.create_subscription(
            MissionStatus, "/krazy8/mission_status", lambda msg: setattr(self, "state", msg.state), latched
        )
        self.create_subscription(PoseStamped, value("click_topic"), self.on_click, 10)
        self.next_level = self.create_client(Trigger, "/krazy8/next_level")
        self.get_logger().info(
            f"goal from a click on {value('click_topic')} (z {self.height} m), out on {value('goal_topic')}"
        )

    def on_click(self, click):
        x, y = click.pose.position.x, click.pose.position.y
        if self.state not in WAITING:
            self.get_logger().warning(
                f"click ({x:.2f}, {y:.2f}) ignored: the mission is {self.state}, not waiting for a goal"
            )
            return
        self.pub.publish(
            goal_from_click(click, self.height, self.frame_id)
        )  # before the call: the planner plans from it
        self.get_logger().info(f"goal ({x:.2f}, {y:.2f}, {self.height:.2f}) from a click: starting the level")
        self.next_level.call_async(Trigger.Request()).add_done_callback(self.on_answer)

    def on_answer(self, future):
        answer = future.result()
        if not answer.success:
            self.get_logger().warning(f"/krazy8/next_level refused: {answer.message}")


def main():
    rclpy.init()
    try:
        rclpy.spin(GoalClickNode())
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
