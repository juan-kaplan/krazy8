"""Mission: the top-level state machine. It never talks to the drones: it asks the planner for a plan, the commander
for modes and the follower for flights. States: IDLE (waiting for the clock, the poses, the planner, the commander
and the follower) -> PLANNING (make_plan with empty starts, only to check the plan: a refused plan is ABORTED and
nobody takes off) -> TAKEOFF -> REPLAN (make_plan again from the measured hover points, so the first setpoint is
where the drones are; refused: ABORTED) -> STREAM (wait for the follower to be READY with the new plan, then ask the
commander for STREAM) -> OUTBOUND -> HOLD -> RETURN (one Follow goal each) -> LAND -> DONE. ABORTED when an action
fails or the commander reports EMERGENCY; after a failure in the air it asks for a landing.

Topic /krazy8/mission_heartbeat (std_msgs/Empty): every 1 / heartbeat_rate s, the whole time.
Topics in: pose_topics (geometry_msgs/PoseStamped, best effort; the latest position of each is kept),
/krazy8/commander_state (krazy8_msgs/CommanderState), /krazy8/follower_status (krazy8_msgs/FollowerStatus).
Service called: /krazy8/make_plan (krazy8_msgs/Plan). Actions called: /krazy8/set_mode (krazy8_msgs/SetMode) and
/krazy8/follow (krazy8_msgs/Follow).
Parameters: pose_topics (in the order of the planner's drone_names), heartbeat_rate (Hz), tick_rate (Hz, the state
machine), ready_timeout (s, how long STREAM waits for the follower). Times are in node (sim) time; the node waits
for /clock because its timers run on it.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from krazy8_msgs.action import Follow, SetMode
from krazy8_msgs.msg import CommanderState, FollowerStatus
from krazy8_msgs.srv import Plan
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Empty

D, SA = Parameter.Type.DOUBLE, Parameter.Type.STRING_ARRAY
MODES = {"TAKEOFF": (SetMode.Goal.TAKEOFF, "REPLAN"), "STREAM": (SetMode.Goal.STREAM, "OUTBOUND"),
         "LAND": (SetMode.Goal.LAND, "DONE")}  # state -> (commander mode to ask for, state when it is done)
SEGMENTS = {"OUTBOUND": (Follow.Goal.OUTBOUND, "HOLD"), "HOLD": (Follow.Goal.HOLD, "RETURN"),
            "RETURN": (Follow.Goal.RETURN, "LAND")}  # state -> (segment to fly, state when it is done)


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        params = [("pose_topics", SA), ("heartbeat_rate", D), ("tick_rate", D), ("ready_timeout", D)]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.state = "IDLE"
        self.entered = 0.0  # node time the state began
        self.busy = False  # a request is out, wait for its answer
        self.plan_id = 0  # the plan that is flown: the replanned one
        self.commander = None  # latest CommanderState
        self.follower = None  # latest FollowerStatus
        self.poses = {}  # pose topic -> latest position
        best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for topic in self.p["pose_topics"]:
            self.create_subscription(PoseStamped, topic, lambda msg, topic=topic: self.poses.update(
                {topic: msg.pose.position}), best_effort)
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(CommanderState, "/krazy8/commander_state", self.on_commander, latched)
        self.create_subscription(FollowerStatus, "/krazy8/follower_status", lambda msg: setattr(self, "follower", msg),
                                 latched)
        self.heartbeat = self.create_publisher(Empty, "/krazy8/mission_heartbeat", 10)
        self.plan = self.create_client(Plan, "/krazy8/make_plan")
        self.set_mode = ActionClient(self, SetMode, "/krazy8/set_mode")
        self.follow = ActionClient(self, Follow, "/krazy8/follow")
        self.create_timer(1.0 / self.p["heartbeat_rate"], lambda: self.heartbeat.publish(Empty()))
        self.create_timer(1.0 / self.p["tick_rate"], self.tick)
        self.get_logger().info("mission: IDLE")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def go(self, state, why=""):
        self.get_logger().info(f"mission: {self.state} -> {state} {why}".rstrip())
        self.state, self.busy, self.entered = state, False, self.now()

    def on_commander(self, msg):
        self.commander = msg
        if CommanderState.EMERGENCY in msg.modes and self.state not in ("ABORTED", "DONE"):
            self.go("ABORTED", f"(commander emergency: {msg.reason})")

    def follower_ready(self):
        """The follower holds the replanned plan and rests at its first setpoint."""
        return (self.follower is not None and self.follower.state == FollowerStatus.READY
                and self.follower.plan_id == self.plan_id)

    def tick(self):
        """One step of the state machine; the answers of requests move it on from their callbacks."""
        if self.busy:
            return
        if self.state in ("IDLE", "PLANNING"):
            ready = (self.commander is not None and self.set_mode.server_is_ready() and self.follow.server_is_ready()
                     and self.plan.service_is_ready() and len(self.poses) == len(self.p["pose_topics"]))
            if ready:
                if self.state == "IDLE":
                    self.go("PLANNING")
                self.request_plan([])
        elif self.state == "REPLAN":
            self.request_plan([self.poses[t] for t in self.p["pose_topics"]])  # where the drones are now
        elif self.state == "STREAM" and not self.follower_ready():
            if self.now() - self.entered > self.p["ready_timeout"]:
                self.fail("the follower is not ready with the new plan")
        elif self.state in MODES:
            mode, next_state = MODES[self.state]
            self.busy = True
            self.set_mode.send_goal_async(SetMode.Goal(mode=mode)).add_done_callback(
                lambda f: self.on_goal(f, next_state))
        elif self.state in SEGMENTS:
            segment, next_state = SEGMENTS[self.state]
            self.busy = True
            self.follow.send_goal_async(Follow.Goal(plan_id=self.plan_id, segment=segment)).add_done_callback(
                lambda f: self.on_goal(f, next_state))

    def request_plan(self, starts):
        self.busy = True
        self.plan.call_async(Plan.Request(starts=starts)).add_done_callback(self.on_plan)

    def on_plan(self, future):
        response = future.result()
        if response.ok:
            self.get_logger().info(f"mission: plan {response.plan_id} accepted")
            self.plan_id = response.plan_id
            self.go("TAKEOFF" if self.state == "PLANNING" else "STREAM")
        elif self.state == "PLANNING" and all(v.startswith("no pose yet") for v in response.violations):
            self.busy = False  # the scenario has not published yet: ask again
        else:
            for v in response.violations:
                self.get_logger().error(f"mission: refused: {v}")
            self.fail("plan refused")

    def on_goal(self, future, next_state):
        handle = future.result()
        if not handle.accepted:
            return self.fail("goal rejected")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, next_state))

    def on_result(self, future, next_state):
        result = future.result().result
        if not result.ok:
            return self.fail(result.message)
        self.go(next_state)

    def fail(self, message):
        """ABORTED; if the drones may be in the air and the commander is not already landing them, ask for a landing."""
        was = self.state
        self.go("ABORTED", f"({was} failed: {message})")
        flying = self.commander is not None and {CommanderState.HIGH_LEVEL, CommanderState.STREAMING} & set(
            self.commander.modes)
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
