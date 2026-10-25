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
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from people_msgs.msg import People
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


# Standalone-executable timeout path: keep resources referenced until process exit.
# Never schedule delayed destruction when an abandoned daemon worker later returns.
_shutdown_retained_nodes = []


class _InferenceStopped(Exception):
    """Internal cooperative exit; shutdown-abandoned results have no telemetry."""


class _NavObservationError(Exception):
    def __init__(self, stage: str, detail: str):
        super().__init__(detail)
        self.stage = stage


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
        self._nav_goals = {}
        self._next_submission_id = 0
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
        issues = classify_frames(*frames)
        if not issues:
            return
        message = (f"Frame audit ({stage}): odom_pose={frames[0]!r}, "
                   f"odom_child/twist={frames[1]!r}, people={frames[2]!r}, "
                   f"Nav2_goal='map'; {'; '.join(issues)}. "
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
        self._poll_nav_goals()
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

        Wait at most one second for inference, without holding the state lock.
        False means the standalone caller must retain this node, not destroy it.
        The event does not cancel HTTP or an already-entered ROS operation.
        """
        with self._state_lock:
            self._stopping.set()
            worker = self._worker
        if worker is None:
            return True
        if worker is threading.current_thread():
            return False
        worker.join(timeout=1.0)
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
        ps = PoseStamped()
        ps.header.frame_id = "map"
        self._check_stopping()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = wx, wy
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(wyaw / 2), math.cos(wyaw / 2)
        goal.poses = [ps]  # TODO (T1.9): append the corridor goal so the robot continues afterwards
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
            future = self.nav.send_goal_async(goal)
        except RuntimeError as exc:
            self._check_stopping()
            self.get_logger().warn(f"Nav2 goal submission failed: {exc}")
            return "submission_error", age
        # Only the worker adds records. The existing timer owns their observation.
        # Retain even if stopping began inside submission; do not log from here.
        with self._state_lock:
            self._next_submission_id += 1
            sid = self._next_submission_id
            self._nav_goals[sid] = {
                "submission_id": sid, "future": future, "goal_uuid": None,
                "stage": "submission", "handle": None, "executing_logged": False,
                "events": [("submission_requested", {
                    "decision": decision, "waypoint": {"x": wx, "y": wy, "yaw": wyaw},
                })],
            }
        return "submitted", age

    def _flush_nav_events(self, record) -> bool:
        """Retain unrecorded events if ROS logging fails; do not duplicate successes."""
        while record["events"]:
            self._check_stopping()
            name, fields = record["events"][0]
            try:
                event = {
                    "event": name, "submission_id": record["submission_id"],
                    "goal_uuid": record["goal_uuid"], "raw_status": None,
                    "event_time_s": self.get_clock().now().nanoseconds / 1e9,
                    **fields,
                }
                logger = self.get_logger()
                message = json.dumps(event)
                self._check_stopping()
                logger.info(message)
            except (RuntimeError, InvalidHandle):
                # Context may be invalidated before the cooperative stop flag.
                # Leave this event queued; do not call another ROS logger here.
                return False
            record["events"].pop(0)
        return True

    def _read_nav_future(self, future, stage):
        """Inspect only completed Futures; failures stored in them may be any Exception."""
        self._check_stopping()
        if not callable(getattr(future, "done", None)) or not callable(getattr(future, "result", None)):
            raise _NavObservationError(stage, "Expected a Future with done() and result()")
        try:
            done = future.done()
        except (RuntimeError, InvalidHandle) as exc:
            raise _NavObservationError(stage, f"{type(exc).__name__}: {exc}") from exc
        if type(done) is not bool:
            raise _NavObservationError(stage, "Future.done() did not return a boolean")
        if not done:
            return False, None
        self._check_stopping()
        try:
            value = future.result()
        except Exception as exc:
            # Narrow external boundary: result() re-raises the Future's stored
            # exception, including non-ROS exceptions; observer bugs are outside.
            raise _NavObservationError(stage, f"{type(exc).__name__}: {exc}") from exc
        return True, value

    def _advance_nav_goal(self, record):
        if not self._flush_nav_events(record):
            return False
        if record["stage"] == "finished":
            return
        if record["stage"] == "submission":
            ready, handle = self._read_nav_future(record["future"], "goal_response")
            if not ready:
                return
            try:
                accepted = handle.accepted
                if type(accepted) is not bool:
                    raise ValueError("Goal acceptance must be a boolean")
                raw_status = getattr(handle, "status", None)
                if type(raw_status) is not int:
                    raw_status = None
                goal_id = getattr(handle, "goal_id", None)
                if goal_id is not None:
                    uuid = goal_id.uuid
                    if isinstance(uuid, (int, bool)):
                        raise ValueError("Goal UUID must contain 16 bytes")
                    uuid = bytes(uuid)
                    if len(uuid) != 16:
                        raise ValueError("Goal UUID must contain 16 bytes")
                    record["goal_uuid"] = uuid.hex()
            except (AttributeError, TypeError, ValueError, RuntimeError, InvalidHandle) as exc:
                raise _NavObservationError("goal_response", f"{type(exc).__name__}: {exc}") from exc
            record["handle"] = handle
            record["stage"] = "request_result" if accepted else "finished"
            record["events"].append(("goal_accepted" if accepted else "goal_rejected",
                                     {"raw_status": raw_status}))
            if not self._flush_nav_events(record):
                return False
            if not accepted:
                return
        if record["stage"] == "request_result":
            self._check_stopping()
            # Advance before invocation: failures are observed, never retried.
            record["stage"] = "result"
            try:
                record["future"] = record["handle"].get_result_async()
            except (AttributeError, TypeError, RuntimeError, InvalidHandle) as exc:
                raise _NavObservationError("result_request", f"{type(exc).__name__}: {exc}") from exc
        ready, result = self._read_nav_future(record["future"], "result_response")
        if ready:
            try:
                status = result.status
                if type(status) is not int:
                    raise ValueError("Result status must be an integer")
            except (AttributeError, TypeError, ValueError, RuntimeError, InvalidHandle) as exc:
                raise _NavObservationError("result_response", f"{type(exc).__name__}: {exc}") from exc
            outcomes = {
                GoalStatus.STATUS_SUCCEEDED: "goal_succeeded",
                GoalStatus.STATUS_ABORTED: "goal_aborted",
                GoalStatus.STATUS_CANCELED: "goal_canceled",
            }
            event = outcomes.get(status, "result_unavailable")
            fields = {"raw_status": status}
            if event == "result_unavailable":
                fields.update(error_stage="result_status", error="Terminal outcome unknown")
            record["events"].append((event, fields))
            record["stage"] = "finished"
        elif not record["executing_logged"]:
            self._check_stopping()
            try:
                status = record["handle"].status
                if type(status) is not int:
                    raise ValueError("Goal status must be an integer")
            except (AttributeError, TypeError, ValueError, RuntimeError, InvalidHandle) as exc:
                raise _NavObservationError("execution_status", f"{type(exc).__name__}: {exc}") from exc
            if status == GoalStatus.STATUS_EXECUTING:
                record["events"].append(("goal_executing", {"raw_status": status}))
                record["executing_logged"] = True

    def _poll_nav_goals(self):
        """Nonblocking observer owned by the existing serialized timer callback.

        State locking protects registration/snapshot/removal, not ROS operations.
        This is not a lifecycle barrier against external context invalidation.
        Pending records have no timeout/eviction and may grow without bound.
        """
        if self._stopping.is_set():
            return
        with self._state_lock:
            records = list(self._nav_goals.values())
        for record in records:
            try:
                self._check_stopping()
                try:
                    if self._advance_nav_goal(record) is False:
                        continue
                except _NavObservationError as exc:
                    record["events"].append(("result_unavailable", {
                        "error_stage": exc.stage, "error": str(exc),
                    }))
                    record["stage"] = "finished"
                if self._flush_nav_events(record) and record["stage"] == "finished":
                    with self._state_lock:
                        self._nav_goals.pop(record["submission_id"], None)
            except _InferenceStopped:
                return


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
                if node.prepare_shutdown():
                    node.destroy_node()
                else:
                    _shutdown_retained_nodes.append(node)
        finally:
            try:
                # Humble's signal handler may already have shut down the context.
                try_shutdown()
            finally:
                # utilities.try_shutdown() does not uninstall signal handlers.
                uninstall_signal_handlers()


if __name__ == "__main__":
    main()
