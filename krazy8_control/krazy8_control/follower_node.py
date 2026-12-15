"""Follower: streams the plan to the commander as full-state setpoints and flies it one segment at a time.

Topic /krazy8/plan (krazy8_msgs/Trajectory, reliable, transient local) in: the plan to fly. It is accepted when its
drone_names are some of ours and its labels hold one run of hold_label; the plan then rests at its first sample and
the drones of the plan are the ones followed and streamed (the others are ignored).
Topics in: poses_topic (motion_capture_tracking_interfaces/NamedPoseArray, best effort), a body per drone named like it.
Topic /krazy8/setpoints (krazy8_msgs/Setpoints): every 1 / stream_rate s the whole time it has a plan: the reference
at plan time tau. Between Follow goals tau does not move and the velocity and acceleration are zero, so the drones
are held at rest at the end of the last segment (the plan is at rest there).
Topic /krazy8/follower_status (krazy8_msgs/FollowerStatus, reliable, transient local): on a new plan and every
1 / status_rate s.
Action /krazy8/follow (krazy8_msgs/Follow, feedback every 1 / status_rate s): OUTBOUND (up to the first hold sample),
HOLD (the hold samples) and RETURN (the rest), asked in that order for the plan it holds. A goal moves tau from the
segment's first sample to its last at the clock rate s, and succeeds when every drone has been within
arrive_tolerance of the last sample for arrive_time. It fails after the segment's nominal duration + arrive_timeout, or if the plan changes.
Clock: one tau for all drones. A drone's lag is tau minus the plan time of the sample nearest to its measured
position, searched search_window s around tau. s falls from 1 at lag_start to min_rate at lag_full (the largest lag),
changes by at most rate_slew per second, and the streamed velocity and acceleration are scaled to match (follow.py).
Parameters: drone_names, poses_topic, frame_id (of the setpoints), hold_label, stream_rate, status_rate (Hz),
search_window, lag_start, lag_full, arrive_time, arrive_timeout (s), min_rate, rate_slew (1/s), arrive_tolerance (m).
All times are in node (sim) time. The action runs in its own thread; the stream timer moves the goal on.
"""

import gc
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from krazy8_msgs.action import Follow
from krazy8_msgs.msg import FollowerStatus, Setpoints, Trajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from .follow import lag, rate_from_lag, sample, scale, segments, slew
from .hold import held, held_since
from .job import Job
from .plan_msg import msg_to_plan
from .pose_input import PoseInput

D, S, SA = Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.STRING_ARRAY


class FollowerNode(Node):
    def __init__(self):
        super().__init__("follower_node")
        params = [
            ("drone_names", SA),
            ("poses_topic", S),
            ("frame_id", S),
            ("hold_label", S),
            ("stream_rate", D),
            ("status_rate", D),
            ("search_window", D),
            ("lag_start", D),
            ("lag_full", D),
            ("min_rate", D),
            ("rate_slew", D),
            ("arrive_tolerance", D),
            ("arrive_time", D),
            ("arrive_timeout", D),
        ]
        for name, type_ in params:
            self.declare_parameter(name, type_)
        self.p = {name: self.get_parameter(name).value for name, _ in params}
        self.p["pose_rate"] = self.declare_parameter(
            "pose_rate", 30.0
        ).value  # Hz of /poses it reads (the stream is 120)
        self.names = list(self.p["drone_names"])
        self.drones = []  # the drones of the plan it holds
        self.plan = None  # the plan it holds (krazy8_core Plan), its id, sample period and segment bounds
        self.plan_id, self.dt, self.bounds = 0, 0.0, ()
        self.at = 0  # sample where the plan rests between goals: the start of the next segment
        self.tau = 0.0  # plan time
        self.rate, self.max_lag = 1.0, 0.0
        self.job, self.job_end = None, Future()
        self.last = None  # node time of the previous tick
        self.poses = {}  # drone name -> latest measured position
        PoseInput(
            self,
            self.p["poses_topic"],
            self.names,
            lambda name, msg: self.poses.update(
                {name: np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])}
            ),
            self.p["pose_rate"],
        )
        latched = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(Trajectory, "/krazy8/plan", self.on_plan, latched)
        self.setpoints = self.create_publisher(Setpoints, "/krazy8/setpoints", 10)
        self.status_pub = self.create_publisher(FollowerStatus, "/krazy8/follower_status", latched)
        self.action = ActionServer(
            self,
            Follow,
            "/krazy8/follow",
            self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=ReentrantCallbackGroup(),
        )  # execute blocks; the timer must run
        self.tick_at, self.tick_took, self.gc_at, self.gc_took = None, 0.0, 0.0, 0.0  # tick timing (lab try 9)
        gc.callbacks.append(self.on_gc)
        self.create_timer(1.0 / self.p["stream_rate"], self.on_tick)
        self.create_timer(1.0 / self.p["status_rate"], self.publish_status)
        self.publish_status()

    def now(self):
        """Node time in seconds (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds / 1e9

    def following(self):
        return self.job is not None and not self.job.done.is_set()

    def on_plan(self, msg):
        """Take a new plan if it is ours and has the segments; it rests at its first sample."""
        try:
            if not msg.drone_names or not set(msg.drone_names) <= set(self.names):
                raise ValueError(f"drone_names {list(msg.drone_names)} are not some of {self.names}")
            plan = msg_to_plan(msg)
            bounds = segments(plan.label, self.p["hold_label"])
        except ValueError as e:
            return self.get_logger().error(f"plan {msg.plan_id} ignored: {e}")
        if self.following():
            self.job.finish(False, "plan changed")
        self.plan, self.plan_id, self.dt, self.bounds = plan, msg.plan_id, msg.dt, bounds
        self.drones = list(msg.drone_names)
        self.at, self.tau, self.rate = 0, 0.0, 1.0
        self.get_logger().info(f"plan {msg.plan_id} ready")
        self.publish_status()

    def refusal(self, goal):
        """Why a goal cannot start now, or an empty string."""
        if self.following():
            return "busy"
        if self.plan is None or goal.plan_id != self.plan_id:
            return f"plan {goal.plan_id} is not the plan held ({self.plan_id})"
        if not 1 <= goal.segment <= len(self.bounds):
            return f"unknown segment {goal.segment}"
        if self.bounds[goal.segment - 1][0] != self.at:
            return f"segment {goal.segment} is out of order"
        if any(n not in self.poses for n in self.drones):
            return "no pose of every drone of the plan yet"
        return ""

    def on_goal(self, goal):
        why = self.refusal(goal)
        if why:
            self.get_logger().warning(f"follow goal refused: {why}")
        return GoalResponse.REJECT if why else GoalResponse.ACCEPT

    async def execute(self, goal_handle):
        """Start moving tau, wait for the stream timer to finish the goal, report. It awaits, so the one executor thread
        keeps running the timer meanwhile."""
        self.rate = 1.0
        self.job = job = Job(goal_handle.request.segment, self.now())
        job.handle, self.job_end = goal_handle, Future()
        await self.job_end  # the stream timer sets it when the job is done
        job.finish(False, "shutdown")  # no effect if the goal already ended
        if rclpy.ok():  # after Ctrl-C the goal cannot be reported
            (goal_handle.succeed if job.ok else goal_handle.abort)()
        return Follow.Result(ok=job.ok, message=job.message)

    def progress(self):
        if not self.following():
            return 0.0
        first, last = self.bounds[self.job.mode - 1]
        return float((self.tau - self.plan.t[first]) / (self.plan.t[last] - self.plan.t[first]))

    def on_gc(self, phase, info):
        if phase == "start":
            self.gc_at = time.monotonic()
        else:
            self.gc_took += time.monotonic() - self.gc_at

    def on_tick(self):
        """Time the tick, then do it."""
        start = time.monotonic()
        if self.tick_at is not None and start - self.tick_at > 0.1:  # find what stalls the 50 Hz stream
            self.get_logger().warn(
                f"tick gap {start - self.tick_at:.3f} s (last tick took {self.tick_took * 1e3:.1f} ms, "
                f"gc since then {self.gc_took * 1e3:.1f} ms, threads {threading.active_count()})"
            )
        self.tick_at, self.gc_took = start, 0.0
        self.tick(start)
        if self.job is not None and self.job.done.is_set() and not self.job_end.done():
            self.job_end.set_result(True)
        self.tick_took = time.monotonic() - start

    def tick(self, _):
        """Move the clock if a goal is running, then stream the reference at tau."""
        now = self.now()
        dt, self.last = (0.0 if self.last is None else now - self.last), now
        if self.plan is None or dt <= 0.0:
            return
        moving, rate_dot = self.following(), 0.0
        if moving:
            first, last = self.bounds[self.job.mode - 1]
            lags = [
                lag(self.plan.pos[i], self.dt, self.tau, self.poses[n], self.p["search_window"])
                for i, n in enumerate(self.drones)
            ]
            self.max_lag = max(lags)
            target = rate_from_lag(self.max_lag, self.p["lag_start"], self.p["lag_full"], self.p["min_rate"])
            rate = slew(self.rate, target, self.p["rate_slew"] * dt)
            rate_dot, self.rate = (rate - self.rate) / dt, rate
            self.tau = min(self.tau + self.rate * dt, float(self.plan.t[last]))
            self.check_arrival(self.job, first, last, now)
        vel, acc = scale(
            sample(self.plan.vel, self.tau, self.dt),
            sample(self.plan.acc, self.tau, self.dt),
            self.rate if moving else 0.0,
            rate_dot,
        )  # at rest between goals
        pos = sample(self.plan.pos, self.tau, self.dt)
        msg = Setpoints(plan_id=self.plan_id, drone_names=self.drones)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p["frame_id"]
        msg.position = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in pos]
        msg.velocity = [Vector3(x=float(x), y=float(y), z=float(z)) for x, y, z in vel]
        msg.acceleration = [Vector3(x=float(x), y=float(y), z=float(z)) for x, y, z in acc]
        self.setpoints.publish(msg)

    def check_arrival(self, job, first, last, now):
        """Finish the goal when every drone has settled at the segment's last sample, or on timeout."""
        end = self.plan.pos[:, last]
        ok = self.tau >= self.plan.t[last] and all(
            np.linalg.norm(self.poses[n] - end[i]) <= self.p["arrive_tolerance"] for i, n in enumerate(self.drones)
        )
        job.since = held_since(job.since, ok, now)
        if held(job.since, now, self.p["arrive_time"]):
            self.at, self.tau = last, float(self.plan.t[last])
            job.finish(True)
        elif now - job.start > self.plan.t[last] - self.plan.t[first] + self.p["arrive_timeout"]:
            job.finish(False, "timeout")

    def publish_status(self):
        """Status and, while a goal runs, its feedback."""
        moving = self.following()
        if moving and self.job.handle is not None:
            self.job.handle.publish_feedback(Follow.Feedback(progress=self.progress()))
        state = (
            FollowerStatus.WAITING
            if self.plan is None
            else FollowerStatus.FOLLOWING
            if moving
            else FollowerStatus.READY
        )
        self.status_pub.publish(
            FollowerStatus(
                plan_id=self.plan_id,
                state=state,
                segment=self.job.mode if moving else 0,
                progress=self.progress(),
                rate=self.rate,
                max_lag=self.max_lag if moving else 0.0,
            )
        )


def main():
    rclpy.init()
    executor = (
        SingleThreadedExecutor()
    )  # the multi-threaded one made the 50 Hz timer late (lab try 9: stalls up to 0.56 s)
    try:
        executor.add_node(FollowerNode())
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: leave quietly
    except Exception:
        if rclpy.ok():
            raise  # a real error; after Ctrl-C the context is already closed and the spin fails: leave quietly
    finally:
        try:
            rclpy.try_shutdown()  # Ctrl-C may have shut the context down in another thread already
        except RuntimeError:
            pass  # rclpy's own check races with that thread: it is shut down either way


if __name__ == "__main__":
    main()
