"""Mission: the top-level state machine. It never talks to the drones: it asks the planner for a plan, the commander
for modes and the follower for flights. It flies the `levels` in a row; level N flies the first N drones of
drone_names (the others stay on the floor, never asked for anything). States: IDLE (waiting for the clock, the poses,
the planner, the commander and the follower) -> PLANNING (make_plan with empty starts, only to check the plan: a refused plan is ABORTED and
nobody takes off) -> TAKEOFF -> REPLAN (make_plan again from the measured hover points, so the first setpoint is
where the drones are; refused: ABORTED) -> STREAM (wait for the follower to be READY with the new plan, then ask the
commander for STREAM) -> OUTBOUND -> HOLD -> RETURN (one Follow goal each) -> LAND -> BETWEEN (the drones are on the
floor and the window may move; the next level starts after next_level_wait s, or, whatever the wait, when someone
calls /krazy8/next_level) -> PLANNING of the next level, and DONE after the last one. The plan of each level is made
when the level starts, with the window where it is then. ABORTED when an action fails or the commander reports
EMERGENCY (the next level never starts); after a failure in the air it asks for a landing. ABORTED and DONE are final:
the answer of a request that was still out then (the goal an emergency cut short) is ignored.
With wait_for_goal (goal:=rviz, someone clicks the goal in RViz): IDLE, once ready, goes to WAIT_GOAL instead of
PLANNING; /krazy8/next_level starts the level there as in BETWEEN; BETWEEN never starts the next level by itself
(next_level_wait is not used); a refused PLANNING goes back to WAIT_GOAL (the reasons are logged, nobody took off). A
refused REPLAN is ABORTED as always.

Topic /krazy8/mission_status (krazy8_msgs/MissionStatus, reliable, transient local): on every state change, with the
level (in BETWEEN and WAIT_GOAL the next one) and its drones. Service /krazy8/next_level (std_srvs/Trigger): in
BETWEEN (and WAIT_GOAL) it starts the next level, otherwise it is refused.

Topic /krazy8/mission_heartbeat (std_msgs/Empty): every 1 / heartbeat_rate s, the whole time.
Topics in: poses_topic (NamedPoseArray, best effort; the latest position of each drone is kept),
/krazy8/commander_state (krazy8_msgs/CommanderState), /krazy8/follower_status (krazy8_msgs/FollowerStatus).
Service called: /krazy8/make_plan (krazy8_msgs/Plan). Actions called: /krazy8/set_mode (krazy8_msgs/SetMode) and
/krazy8/follow (krazy8_msgs/Follow).
Parameters: drone_names, poses_topic, levels (the levels to fly, in order, each the
number of drones), next_level_wait (s in BETWEEN before the next level starts by itself; 0: wait for the service),
heartbeat_rate (Hz), tick_rate (Hz, the state machine), ready_timeout (s, how long STREAM waits for the follower),
wait_for_goal (default false; real.launch.py sets it with goal:=rviz). Times are in node (sim) time; the node waits
for /clock because its timers run on it.
"""

import time
import rclpy
from krazy8_msgs.action import Follow, SetMode
from krazy8_msgs.msg import CommanderState, FollowerStatus, MissionStatus
from krazy8_msgs.srv import Plan
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from .pose_input import PoseInput

D, S, SA, IA = (Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.STRING_ARRAY, Parameter.Type.INTEGER_ARRAY)
MODES = {
    "TAKEOFF": (SetMode.Goal.TAKEOFF, "REPLAN"),
    "STREAM": (SetMode.Goal.STREAM, "OUTBOUND"),
    "LAND": (SetMode.Goal.LAND, "BETWEEN"),
}  # state -> (commander mode to ask for, state when it is done)
SEGMENTS = {
    "OUTBOUND": (Follow.Goal.OUTBOUND, "HOLD"),
    "HOLD": (Follow.Goal.HOLD, "RETURN"),
    "RETURN": (Follow.Goal.RETURN, "LAND"),
}  # state -> (segment to fly, state when it is done)


def level_drones(names, level):
    """The drones that fly in a level: the first `level` of them."""
    return list(names[:level])


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        params = [
            ("drone_names", SA),
            ("poses_topic", S),
            ("levels", IA),
            ("next_level_wait", D),
            ("heartbeat_rate", D),
            ("tick_rate", D),
            ("ready_timeout", D),
        ]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.wait_for_goal = self.declare_parameter(
            "wait_for_goal", False
        ).value  # only real.launch.py goal:=rviz sets it
        self.state = "IDLE"
        self.i = 0  # index in `levels` of the level being flown; in BETWEEN, of the next one
        self.entered = 0.0  # node time the state began
        self.busy = False  # a request is out, wait for its answer
        self.plan_id = 0  # the plan that is flown: the replanned one
        self.commander = None  # latest CommanderState
        self.follower = None  # latest FollowerStatus
        self.poses = {}  # drone name -> latest position
        PoseInput(
            self,
            self.p["poses_topic"],
            self.p["drone_names"],
            lambda name, msg: self.poses.update({name: msg.pose.position}),
        )
        latched = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(CommanderState, "/krazy8/commander_state", self.on_commander, latched)
        self.create_subscription(
            FollowerStatus, "/krazy8/follower_status", lambda msg: setattr(self, "follower", msg), latched
        )
        self.status = self.create_publisher(MissionStatus, "/krazy8/mission_status", latched)
        self.create_service(Trigger, "/krazy8/next_level", self.on_next_level)
        self.heartbeat = self.create_publisher(Empty, "/krazy8/mission_heartbeat", 10)
        self.plan = self.create_client(Plan, "/krazy8/make_plan")
        self.set_mode = ActionClient(self, SetMode, "/krazy8/set_mode")
        self.follow = ActionClient(self, Follow, "/krazy8/follow")
        self.create_timer(1.0 / self.p["heartbeat_rate"], lambda: self.heartbeat.publish(Empty()))
        self.create_timer(1.0 / self.p["tick_rate"], self.tick)
        self.get_logger().info("mission: IDLE")
        self.publish_status()

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def drones(self):
        """The drones of the current level (in BETWEEN, of the next one)."""
        return level_drones(self.p["drone_names"], self.p["levels"][min(self.i, len(self.p["levels"]) - 1)])

    def over(self):
        """The mission ended (ABORTED or DONE): nothing moves it any more."""
        return self.state in ("ABORTED", "DONE")

    def go(self, state, why=""):
        self.get_logger().info(f"mission: {self.state} -> {state} {why}".rstrip())
        self.state, self.busy, self.entered = state, False, self.now()
        self.publish_status()

    def publish_status(self):
        self.status.publish(MissionStatus(state=self.state, drone_names=self.drones(), level=len(self.drones())))

    def on_next_level(self, request, response):
        response.success = self.state in ("BETWEEN", "WAIT_GOAL")
        response.message = "" if response.success else f"not between levels (mission is {self.state})"
        if response.success:
            self.go("PLANNING")
        return response

    def on_commander(self, msg):
        self.commander = msg
        if CommanderState.EMERGENCY in msg.modes and not self.over():
            self.go("ABORTED", f"(commander emergency: {msg.reason})")

    def follower_ready(self):
        """The follower holds the replanned plan and rests at its first setpoint."""
        return (
            self.follower is not None
            and self.follower.state == FollowerStatus.READY
            and self.follower.plan_id == self.plan_id
        )

    def tick(self):
        """One step of the state machine; the answers of requests move it on from their callbacks."""
        if self.busy:
            return
        if self.state in ("IDLE", "PLANNING"):
            ready = (
                self.commander is not None
                and self.set_mode.server_is_ready()
                and self.follow.server_is_ready()
                and self.plan.service_is_ready()
                and all(n in self.poses for n in self.drones())
            )
            if ready and self.state == "IDLE" and self.wait_for_goal:
                self.go("WAIT_GOAL", "(click 2D Goal Pose in RViz)")
            elif ready:
                if self.state == "IDLE":
                    self.go("PLANNING")
                self.request_plan([])
        elif self.state == "REPLAN":
            self.request_plan([self.poses[n] for n in self.drones()])  # where the drones are now
        elif self.state == "BETWEEN":
            wait = self.p["next_level_wait"]
            if (
                not self.wait_for_goal and wait > 0 and self.now() - self.entered >= wait
            ):  # with a goal to click: never by itself
                self.go("PLANNING")
        elif self.state == "STREAM" and not self.follower_ready():
            if self.now() - self.entered > self.p["ready_timeout"]:
                self.fail("the follower is not ready with the new plan")
        elif self.state in MODES:
            mode, next_state = MODES[self.state]
            self.busy = True
            self.set_mode.send_goal_async(SetMode.Goal(mode=mode, drone_names=self.drones())).add_done_callback(
                lambda f: self.on_goal(f, next_state)
            )
        elif self.state in SEGMENTS:
            segment, next_state = SEGMENTS[self.state]
            self.busy = True
            self.follow.send_goal_async(Follow.Goal(plan_id=self.plan_id, segment=segment)).add_done_callback(
                lambda f: self.on_goal(f, next_state)
            )

    def request_plan(self, starts):
        self.busy = True
        self.plan.call_async(Plan.Request(drone_names=self.drones(), starts=starts)).add_done_callback(self.on_plan)

    def on_plan(self, future):
        if self.over():
            return  # asked before the commander's emergency ended the mission
        response = future.result()
        if response.ok:
            self.get_logger().info(f"mission: plan {response.plan_id} accepted")
            self.plan_id = response.plan_id
            self.go("TAKEOFF" if self.state == "PLANNING" else "STREAM")
        elif (
            self.state == "PLANNING"
            and not self.wait_for_goal
            and all(v.startswith(("no pose yet", "no steady origin yet")) for v in response.violations)
        ):
            self.busy = (
                False  # the scenario has not published yet, or the drones have not stood still long enough: ask again
            )
        else:
            for v in response.violations:
                self.get_logger().error(f"mission: refused: {v}")
            if self.state == "PLANNING" and self.wait_for_goal:
                return self.go("WAIT_GOAL", "(plan refused: nobody took off; click another goal)")
            self.fail("plan refused")

    def on_goal(self, future, next_state):
        if self.over():
            return
        handle = future.result()
        if not handle.accepted:
            return self.fail("goal rejected")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, next_state))

    def on_result(self, future, next_state):
        if self.over():
            return  # the goal the emergency cut short, answered late: ABORTED is not left, nor entered twice
        result = future.result().result
        if not result.ok:
            return self.fail(result.message)
        if next_state == "BETWEEN":
            self.i += 1
            if self.i == len(self.p["levels"]):
                next_state = "DONE"
        self.go(next_state)

    def fail(self, message):
        """ABORTED; if the drones may be in the air and the commander is not already landing them, ask for a landing."""
        was = self.state
        self.go("ABORTED", f"({was} failed: {message})")
        flying = self.commander is not None and {CommanderState.HIGH_LEVEL, CommanderState.STREAMING} & set(
            self.commander.modes
        )
        if flying:
            self.set_mode.send_goal_async(SetMode.Goal(mode=SetMode.Goal.LAND, drone_names=self.drones()))


def main():
    rclpy.init()
    try:
        rclpy.spin(MissionNode())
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
