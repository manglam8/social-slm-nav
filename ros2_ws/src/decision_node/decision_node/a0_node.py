"""A0 decision node (T1.9): one-line prompt, one-word answer, waypoint to Nav2.

Starting point only. Assumptions to verify in Week 1 and log in DECISIONS.md:
- pedestrians arrive as people_msgs/People (what nav2_social_costmap_plugin reads);
  if HuNavSim publishes something else, add a relay node (T1.6);
- pedestrian positions and robot odometry share one frame (true in simulation if
  odom is not drifting; switch to a TF lookup if not);
- the Gazebo world name below matches `ign service -l | grep control`.
"""
from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from people_msgs.msg import People
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.exceptions import InvalidHandle
from rclpy.node import Node
from std_msgs.msg import String

from decision_node.ollama_client import A0_SCHEMA, ask
from decision_node.frame_checks import classify_frames
from decision_node.freshness import (
    inference_diagnostics, input_freshness_reason, validate_input_age_limit,
    decision_expiry, validate_decision_age_limit,
)
from decision_node.prompts import Person, a0_prompt, nearest
from decision_node.waypoints import decision_to_waypoint
from run_harness.world_control import PausedWorld


class _InferenceStopped(Exception):
    """Internal cooperative exit; shutdown-abandoned results have no telemetry."""


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class A0Node(Node):
    def __init__(self):
        super().__init__("a0_decision_node")
        p = self.declare_parameter
        self.model = p("model", "qwen2.5:0.5b").value
        self.interval_s = p("interval_s", 2.0).value          # starting value
        self.enforce_input_freshness = p("enforce_input_freshness", False).value
        self.enforce_decision_expiry = p("enforce_decision_expiry", False).value
        # Provisional delivery threshold, not a validated navigation safety limit.
        self.max_input_age_s = p("max_input_age_s", self.interval_s).value
        validate_input_age_limit(self.max_input_age_s)
        # Independent phase-2 submission policy; no navigation safety guarantee.
        self.max_decision_age_s = p("max_decision_age_s", self.interval_s).value
        validate_decision_age_limit(self.max_decision_age_s)
        self.radius_m = p("radius_m", 10.0).value             # starting value
        self.lookahead_m = p("lookahead_m", 3.0).value        # starting value
        self.offset_m = p("offset_m", 0.8).value              # starting value
        self.phase = p("phase", 1).value                      # 1 = pause world, 2 = moving
        self.world = p("world_name", "TODO_world_name").value
        self.goal_frame = p("goal_frame", "map").value
        if not isinstance(self.goal_frame, str) or not self.goal_frame.strip():
            raise ValueError("goal_frame must be a nonempty string")
        # Dynamic declarations allow NOT_SET and both integer/double overrides.
        # Coordinates are required at startup; zero is a valid explicit value.
        try:
            for name in ("goal_x", "goal_y"):
                value = p(name, None, ParameterDescriptor(dynamic_typing=True)).value
                if value is None:
                    raise ValueError(f"{name} is required; supply a finite numeric coordinate")
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f"{name} must be a finite numeric coordinate")
                setattr(self, name, float(value))
        except ValueError:
            # main() has no reference to a node whose constructor failed.
            self.destroy_node()
            raise
        self.ollama_url = p("ollama_url", "http://localhost:11434").value
        people_topic = p("people_topic", "/people").value
        odom_topic = p("odom_topic", "/odom").value

        self.pose = None          # (x, y, yaw, vx)
        self.people = ()          # immutable (pid, x, y, vx, vy) records, world frame
        self.odom_received = None
        self.people_received = None
        self._odom_frames = (None, None)  # Pose header frame and child/twist frame.
        self._people_frame = None
        self._state_lock = threading.Lock()
        self._stopping = threading.Event()
        self._worker = None
        self.busy = False
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(People, people_topic, self._on_people, 10)
        self.pub = self.create_publisher(String, "slm_decision", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.create_timer(self.interval_s, self._tick)

    def _on_odom(self, msg: Odometry):
        received = time.monotonic()
        q = msg.pose.pose.orientation
        pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, _yaw(q),
                msg.twist.twist.linear.x)
        frames = (getattr(getattr(msg, "header", None), "frame_id", None),
                  getattr(msg, "child_frame_id", None))
        with self._state_lock:
            self.pose, self.odom_received, self._odom_frames = pose, received, frames

    def _on_people(self, msg: People):
        received = time.monotonic()
        people = tuple((i, pp.position.x, pp.position.y, pp.velocity.x, pp.velocity.y)
                       for i, pp in enumerate(msg.people))
        frame = getattr(getattr(msg, "header", None), "frame_id", None)
        with self._state_lock:
            self.people, self.people_received, self._people_frame = people, received, frame

    def _audit_frames(self, stage: str, frames):
        """Warn about declared labels only; never gate inference or navigation."""
        if self._stopping.is_set():
            return
        issues = classify_frames(*frames, goal_frame=self.goal_frame)
        if not issues:
            return
        message = (f"Frame audit ({stage}): odom_pose={frames[0]!r}, "
                   f"odom_child/twist={frames[1]!r}, people={frames[2]!r}, "
                   f"Nav2_goal={self.goal_frame!r}; {'; '.join(issues)}. "
                   "Diagnostic only; no frame conversion or navigation gating.")
        try:
            logger = self.get_logger()
            if self._stopping.is_set():
                return
            logger.warn(message, throttle_duration_sec=5.0)
        except (RuntimeError, InvalidHandle):
            # ROS context invalidation can precede the cooperative stop flag.
            # A diagnostic logging failure must not change the dispatch policy.
            pass

    def _robot_frame(self, pose, people) -> list[Person]:
        x, y, yaw, v = pose
        c, s = math.cos(-yaw), math.sin(-yaw)
        out = []
        for pid, px, py, pvx, pvy in people:
            dx, dy = px - x, py - y
            rx, ry = c * dx - s * dy, s * dx + c * dy
            rvx, rvy = c * pvx - s * pvy, s * pvx + c * pvy
            out.append(Person(pid, rx, ry, rvx, rvy))
        return out

    def _tick(self):
        if self._stopping.is_set():
            return
        with self._state_lock:
            if (self._stopping.is_set() or self.busy
                    or (self._worker is not None and self._worker.is_alive())):
                return
            # Also starts phase-2 inference age, no later than snapshot capture.
            captured = time.monotonic()
            # Missing data remains ineligible even when age enforcement is off.
            reason = None
            if self.pose is None or self.odom_received is None:
                reason = "missing /odom"
            elif self.enforce_input_freshness:
                reason = input_freshness_reason(
                    captured, self.odom_received, self.people_received, self.max_input_age_s)
            elif self.people_received is None:
                reason = "missing /people"
            if reason is None:
                pose, people = self.pose, self.people
                frames = (*self._odom_frames, self._people_frame)
                self.busy = True  # Atomic freshness check and inference reservation.
        if reason is not None:
            if self._stopping.is_set():
                return
            self.get_logger().warn(f"Skipping inference: {reason}", throttle_duration_sec=5.0)
            return
        handed_off = False
        try:
            scene_started = captured if self.phase == 2 else None
            self._audit_frames("inference_snapshot", frames)
            target = nearest(self._robot_frame(pose, people), self.radius_m)
            if target is None:
                return
            prompt = a0_prompt(target)
            if self.phase == 1:
                handed_off = True  # _decide owns cleanup, even on exceptions.
                self._decide(prompt)  # Blocking on purpose: the world is paused.
            else:
                with self._state_lock:
                    if self._stopping.is_set():
                        return
                    self._worker = threading.Thread(
                        target=self._decide, args=(prompt, scene_started), daemon=True)
                    try:
                        # Registration and start must be indivisible to shutdown.
                        self._worker.start()
                    except RuntimeError:
                        self._worker = None
                        raise
                    handed_off = True
        finally:
            if not handed_off:
                with self._state_lock:
                    self.busy = False

    def prepare_shutdown(self) -> bool:
        """Stop new work; allow destruction only after the tracked worker exits.

        Wait for inference to exit, without holding the state lock.
        False rejects destruction from the worker itself.
        The event does not cancel HTTP or an already-entered ROS operation.
        """
        with self._state_lock:
            self._stopping.set()
            worker = self._worker
        if worker is None:
            return True
        if worker is threading.current_thread():
            return False
        worker.join()
        return not worker.is_alive()

    def _check_stopping(self):
        if self._stopping.is_set():
            raise _InferenceStopped()

    def _decide(self, prompt: str, scene_started: float | None = None):
        try:
            self._check_stopping()
            with PausedWorld(self.world, enabled=(self.phase == 1)) as pw:
                self._check_stopping()
                reply = ask(self.model, prompt, A0_SCHEMA, url=self.ollama_url)
                self._check_stopping()
            decision = reply.parsed["decision"] if reply.valid else None
            # Phase 1 reports null/false; this is a phase-2 cadence diagnostic only.
            age, outdated = inference_diagnostics(
                self.phase, scene_started,
                time.monotonic() if self.phase == 2 else None, self.interval_s)
            self._check_stopping()
            telemetry = {
                "t": self.get_clock().now().nanoseconds / 1e9,
                "phase": self.phase, "paused_ok": pw.ok, "model": self.model,
                "prompt": prompt, "raw": reply.raw, "decision": decision,
                "valid": reply.valid, "wall_s": reply.wall_s,
                "total_duration_s": reply.total_duration_s, "error": reply.error,
                "metadata_error": reply.metadata_error,
                "inference_age_s": age, "decision_outdated": outdated,
            }
            status, dispatch_age = "invalid_reply", None
            if decision is not None:
                self._check_stopping()
                status, dispatch_age = self._send(decision, scene_started)
            # Keep t and inference_age_s captured at inference completion, even
            # though telemetry is published after the local submission attempt.
            telemetry.update(dispatch_status=status, dispatch_check_age_s=dispatch_age)
            message = String(data=json.dumps(telemetry))
            self._check_stopping()
            self.pub.publish(message)
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _send(self, decision: str, scene_started: float | None = None
              ) -> tuple[str, float | None]:
        """Report local invocation only; no goal acceptance/completion is implied."""
        self._check_stopping()
        age, expired = decision_expiry(
            self.phase, scene_started, time.monotonic() if self.phase == 2 else None,
            self.max_decision_age_s)
        if self.enforce_decision_expiry and expired:
            return "expired", age
        with self._state_lock:
            if self.pose is None:
                return "missing_pose", age
            x, y, yaw, _ = self.pose  # Preserve navigation's latest-pose behavior.
            frames = (*self._odom_frames, self._people_frame)
        self._audit_frames("dispatch_latest_pose", frames)
        wx, wy, wyaw = decision_to_waypoint(decision, x, y, yaw, self.lookahead_m, self.offset_m)
        goal = NavigateThroughPoses.Goal()
        self._check_stopping()
        stamp = self.get_clock().now().to_msg()
        # Preserve the current straight-corridor heading for both poses.
        qz, qw = math.sin(wyaw / 2), math.cos(wyaw / 2)
        norm = math.hypot(qz, qw)
        poses = []
        for px, py in ((wx, wy), (self.goal_x, self.goal_y)):
            ps = PoseStamped()
            self._check_stopping()
            ps.header.frame_id = self.goal_frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y = px, py
            ps.pose.orientation.z, ps.pose.orientation.w = qz / norm, qw / norm
            poses.append(ps)
        goal.poses = poses
        self._check_stopping()
        try:
            available = self.nav.wait_for_server(timeout_sec=1.0)
        except RuntimeError as exc:
            self._check_stopping()
            self.get_logger().warn(f"Nav2 server wait failed: {exc}")
            return "submission_error", age
        self._check_stopping()
        if not available:
            self.get_logger().warn("navigate_through_poses action server not available")
            return "server_unavailable", age
        # Final eligibility check includes goal preparation and server waiting.
        age, expired = decision_expiry(
            self.phase, scene_started, time.monotonic() if self.phase == 2 else None,
            self.max_decision_age_s)
        if self.enforce_decision_expiry and expired:
            return "expired", age
        self._check_stopping()
        try:
            self.nav.send_goal_async(goal)
        except RuntimeError as exc:
            self._check_stopping()
            self.get_logger().warn(f"Nav2 goal submission failed: {exc}")
            return "submission_error", age
        return "submitted", age


def main():
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import uninstall_signal_handlers
    from rclpy.utilities import try_shutdown

    rclpy.init()
    node = None
    try:
        node = A0Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                if not node.prepare_shutdown():
                    raise RuntimeError("Cannot destroy the node from its inference worker")
                node.destroy_node()
        finally:
            try:
                # Humble's signal handler may already have shut down the context.
                try_shutdown()
            finally:
                # utilities.try_shutdown() does not uninstall signal handlers.
                uninstall_signal_handlers()


if __name__ == "__main__":
    main()
