"""Mission: the top-level state machine. It never talks to the drones: it asks the planner for a plan and the
commander for modes. States: IDLE (waiting for the clock, the poses, the planner and the commander) -> PLANNING
(make_plan with empty starts; a refused plan is ABORTED and nobody takes off) -> TAKEOFF -> HOVER (hover_time, which
stands in for the flight until the follower exists) -> LAND -> DONE. ABORTED when an action fails or the commander
reports EMERGENCY; after a failure it asks for a landing.

Topic /krazy8/mission_heartbeat (std_msgs/Empty): every 1 / heartbeat_rate s, the whole time.
Topics in: pose_topics (geometry_msgs/PoseStamped, best effort, only to know the drones are there),
/krazy8/commander_state (krazy8_msgs/CommanderState).
Service called: /krazy8/make_plan (krazy8_msgs/Plan). Action called: /krazy8/set_mode (krazy8_msgs/SetMode).
Parameters: pose_topics, heartbeat_rate (Hz), tick_rate (Hz, the state machine), hover_time (s). Times are in node
(sim) time; the node waits for /clock because its timers run on it.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.action import SetMode
from krazy8_msgs.msg import CommanderState
from krazy8_msgs.srv import Plan
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Empty

D, SA = Parameter.Type.DOUBLE, Parameter.Type.STRING_ARRAY


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        params = [("pose_topics", SA), ("heartbeat_rate", D), ("tick_rate", D), ("hover_time", D)]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.state = "IDLE"
        self.busy = False  # a request is out, wait for its answer
        self.hover_start = None
        self.commander = None  # latest CommanderState
        self.poses = set()  # topics with a pose so far
        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for topic in self.p["pose_topics"]:
            self.create_subscription(PoseStamped, topic, lambda _, topic=topic: self.poses.add(topic), best_effort)
        self.create_subscription(CommanderState, "/krazy8/commander_state", self.on_commander, QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.heartbeat = self.create_publisher(Empty, "/krazy8/mission_heartbeat", 10)
        self.plan = self.create_client(Plan, "/krazy8/make_plan")
        self.set_mode = ActionClient(self, SetMode, "/krazy8/set_mode")
        self.create_timer(1.0 / self.p["heartbeat_rate"], lambda: self.heartbeat.publish(Empty()))
        self.create_timer(1.0 / self.p["tick_rate"], self.tick)
        self.get_logger().info("mission: IDLE")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def go(self, state, why=""):
        self.get_logger().info(f"mission: {self.state} -> {state} {why}".rstrip())
        self.state, self.busy = state, False

    def on_commander(self, msg):
        self.commander = msg
        if CommanderState.EMERGENCY in msg.modes and self.state not in ("ABORTED", "DONE"):
            self.go("ABORTED", f"(commander emergency: {msg.reason})")

    def tick(self):
        """One step of the state machine; the answers of requests move it on from their callbacks."""
        if self.busy:
            return
        if self.state in ("IDLE", "PLANNING"):
            ready = (self.commander is not None and self.set_mode.server_is_ready() and self.plan.service_is_ready()
                     and len(self.poses) == len(self.p["pose_topics"]))
            if ready:
                if self.state == "IDLE":
                    self.go("PLANNING")
                self.busy = True
                self.plan.call_async(Plan.Request()).add_done_callback(self.on_plan)
        elif self.state == "HOVER" and self.now() - self.hover_start >= self.p["hover_time"]:
            self.ask("LAND", SetMode.Goal.LAND, "DONE")

    def on_plan(self, future):
        response = future.result()
        if response.ok:
            self.get_logger().info(f"mission: plan {response.plan_id} accepted")
            self.ask("TAKEOFF", SetMode.Goal.TAKEOFF, "HOVER")
        elif all(v.startswith("no pose yet") for v in response.violations):
            self.busy = False  # the scenario has not published yet: ask again
        else:
            self.go("ABORTED", "(plan refused)")
            for v in response.violations:
                self.get_logger().error(f"mission: refused: {v}")

    def ask(self, state, mode, next_state):
        """Enter `state` and ask the commander for `mode`; `next_state` when it succeeds."""
        self.go(state)
        self.busy = True
        self.set_mode.send_goal_async(SetMode.Goal(mode=mode)).add_done_callback(
            lambda f: self.on_goal(f, next_state))

    def on_goal(self, future, next_state):
        handle = future.result()
        if not handle.accepted:
            return self.fail("goal rejected")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, next_state))

    def on_result(self, future, next_state):
        result = future.result().result
        if not result.ok:
            return self.fail(result.message)
        if next_state == "HOVER":
            self.hover_start = self.now()
        self.go(next_state)

    def fail(self, message):
        """ABORTED; if the drones may be in the air and the commander is not already landing them, ask for a landing."""
        was = self.state
        self.go("ABORTED", f"({was} failed: {message})")
        flying = self.commander is not None and CommanderState.HIGH_LEVEL in self.commander.modes
        if flying:
            self.set_mode.send_goal_async(SetMode.Goal(mode=SetMode.Goal.LAND))


def main():
    rclpy.init()
    try:
        rclpy.spin(MissionNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: leave quietly
    except Exception:
        if rclpy.ok():
            raise  # a real error; after Ctrl-C the context is already closed and the spin fails: leave quietly
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
