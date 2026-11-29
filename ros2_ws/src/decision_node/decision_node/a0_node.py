"""A0 decision node (T1.9): one-line prompt, one-word answer, waypoint to Nav2.

Starting point only. Assumptions to verify in Week 1 and log in DECISIONS.md:
- pedestrians arrive as people_msgs/People (what nav2_social_costmap_plugin reads);
  if HuNavSim publishes something else, add a relay node (T1.6);
- pedestrian positions and velocities are expressed in map; robot pose comes
  from the latest available map -> base_link TF;
- the Gazebo world name below matches `ign service -l | grep control`.
"""
from __future__ import annotations

import json
import math
import threading

import rclpy
import rclpy.time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from people_msgs.msg import People
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from decision_node.ollama_client import A0_SCHEMA, ask
from decision_node.features import a1_features
from decision_node.prompts import Person, a0_prompt, a0t_prompt, a1_prompt, free_space, nearest, standing_pair
from decision_node.waypoints import decision_to_waypoint, lane_change_allowed
from run_harness.world_control import PausedWorld


class _InferenceStopped(Exception):
    """Internal cooperative exit; shutdown-abandoned results have no telemetry."""


def _yaw(q) -> float:
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("non-finite TF quaternion")
    norm = math.hypot(*values)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("invalid TF quaternion norm")
    x, y, z, w = (v / norm for v in values)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class A0Node(Node):
    def __init__(self):
        super().__init__("a0_decision_node")
        p = self.declare_parameter
        self.model = p("model", "llama3.2:3b").value
        self.interval_s = p("interval_s", 2.0).value          # starting value
        self.radius_m = p("radius_m", 10.0).value             # starting value
        self.lookahead_m = p("lookahead_m", 3.0).value        # starting value
        self.offset_m = p("offset_m", 0.8).value              # starting value
        self.final_approach_m = p("final_approach_m", 1.5).value  # no lane change this close to the goal
        # Nov 28: send the endpoint goal at start-up, before the first decision, so the robot does not
        # stand still for the first tick (A0) or two (A1). Decisions then replace it (conditions A0S, A1S).
        self.start_goal = bool(p("start_goal", False).value)
        self.corridor_half_width_m = p("corridor_half_width_m", 1.5).value  # A0T free space; walls at y = +/-1.5
        self._start_sent = False
        self.prompt_stage = p("prompt_stage", "A0").value      # A0, or A1 = A0 + computed features (T2.3)
        if self.prompt_stage not in ("A0", "A1", "A0T"):
            self.destroy_node()
            raise ValueError("prompt_stage must be A0, A1 or A0T")
        self._last_pose = None    # (sim time s, x, y) at the previous tick, for the robot's velocity (A1)
        self._speeds = {}         # person id -> recent speeds at ticks, oldest first (A1)
        self.phase = p("phase", 1).value                      # 1 = pause world, 2 = moving
        self.world = p("world_name", "TODO_world_name").value
        self.goal_frame = p("goal_frame", "map").value
        # Dynamic declarations allow NOT_SET and both integer/double overrides.
        # Coordinates are required at startup; zero is a valid explicit value.
        try:
            if self.goal_frame != "map":
                raise ValueError("goal_frame must equal map")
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

        self.people = None        # immutable (pid, x, y, vx, vy) records, world frame
        self._people_frame = None
        self._state_lock = threading.Lock()
        self._stopping = threading.Event()
        self._worker = None
        self.busy = False
        self._goal_attempted = False
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(People, people_topic, self._on_people, 10)
        self.pub = self.create_publisher(String, "slm_decision", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.create_timer(self.interval_s, self._tick)
        self._start_timer = self.create_timer(0.5, self._start_tick) if self.start_goal else None

    def _start_tick(self):
        """start_goal: send the endpoint once, as soon as TF and Nav2 allow; retried every 0.5 s."""
        if self._start_sent or self._stopping.is_set():
            if self._start_timer is not None:
                self._start_timer.cancel()
            return
        with self._state_lock:
            if self.busy:
                return
            self.busy = True
        try:
            status = self._send(None, start=True)
            if status == "submitted":
                self._start_sent = True
                self.get_logger().info("start_goal: endpoint sent before the first decision")
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _map_pose(self):
        """Return a fresh lookup result; failures never reuse an earlier pose."""
        if self._stopping.is_set():
            return None
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            if tf.header.frame_id != "map" or tf.child_frame_id != "base_link":
                raise ValueError("unexpected TF frame IDs")
            t = tf.transform.translation
            if not all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                raise ValueError("non-finite TF translation")
            return t.x, t.y, _yaw(tf.transform.rotation)
        except (TransformException, ValueError, TypeError, AttributeError) as exc:
            if not self._stopping.is_set():
                self.get_logger().warn(
                    f"Skipping operation: map -> base_link TF unavailable or invalid: {exc}",
                    throttle_duration_sec=5.0)
            return None

    def _on_people(self, msg: People):
        people = tuple((i, pp.position.x, pp.position.y, pp.velocity.x, pp.velocity.y)
                       for i, pp in enumerate(msg.people))
        frame = getattr(getattr(msg, "header", None), "frame_id", None)
        with self._state_lock:
            self.people, self._people_frame = people, frame

    def _robot_frame(self, pose, people) -> list[Person]:
        x, y, yaw = pose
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
            reason = None
            if self.people is None:
                reason = "missing /people"
            elif self._people_frame != "map":
                reason = "people frame must equal map"
            if reason is None:
                people = self.people
                self.busy = True  # Reserve inference or fallback with the snapshot.
        if reason is not None:
            if self._stopping.is_set():
                return
            self.get_logger().warn(f"Skipping inference: {reason}", throttle_duration_sec=5.0)
            return
        handed_off = False
        try:
            pose = self._map_pose()
            if pose is None:
                return
            in_robot_frame = self._robot_frame(pose, people)
            target = nearest(in_robot_frame, self.radius_m)
            a1_inputs = self._a1_update(pose, people, target) if self.prompt_stage == "A1" else None
            if self.prompt_stage == "A1" and target is not None and a1_inputs is None:
                return  # first tick: robot velocity not known yet; decide at the next tick
            if target is None:
                with self._state_lock:
                    if self._goal_attempted:
                        return
                action, args = self._fallback, ()
            else:
                pair = standing_pair(in_robot_frame, target) if self.prompt_stage == "A0T" else None
                if pair is not None:
                    wy = {pid: py for pid, _px, py, _vx, _vy in people}  # world y (corridor along +x)
                    ys = sorted((wy[target.pid], wy[pair.pid]))
                    prompt = a0t_prompt(target, pair, free_space(ys[1], ys[0], self.corridor_half_width_m))
                else:
                    prompt = a0_prompt(target) if a1_inputs is None else a1_prompt(target, *a1_inputs, None)
                action, args = self._decide, (prompt,)
            if self.phase == 1:
                handed_off = True  # The selected action owns cleanup on exceptions.
                action(*args)  # Phase-1 inference remains synchronous.
            else:
                with self._state_lock:
                    if self._stopping.is_set():
                        return
                    self._worker = threading.Thread(
                        target=action, args=args, daemon=True)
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

    def _a1_update(self, pose, people, target):
        """Update A1 history every tick; return (closest approach, time, trend) for the target.

        Robot velocity is the displacement since the previous tick over simulation time (the
        ticks are interval_s apart), rotated into the robot frame. Person speed history keeps the
        last 3 ticks (about 4 s). Group flow is not used: with two people there is no flow.
        """
        x, y, yaw = pose
        now = self.get_clock().now().nanoseconds / 1e9
        known = self._last_pose is not None and now - self._last_pose[0] > 1e-3
        vx = vy = 0.0
        if known:
            dt = now - self._last_pose[0]
            mvx, mvy = (x - self._last_pose[1]) / dt, (y - self._last_pose[2]) / dt
            c, s = math.cos(-yaw), math.sin(-yaw)
            vx, vy = c * mvx - s * mvy, s * mvx + c * mvy
        self._last_pose = (now, x, y)
        for pid, _px, _py, pvx, pvy in people:
            self._speeds[pid] = (self._speeds.get(pid, []) + [math.hypot(pvx, pvy)])[-3:]
        if target is None or not known:  # no robot velocity on the first tick
            return None
        return a1_features(target.x, target.y, target.vx, target.vy, vx, vy,
                           self._speeds.get(target.pid, []))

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

    def _decide(self, prompt: str):
        try:
            self._check_stopping()
            with PausedWorld(self.world, enabled=(self.phase == 1)) as pw:
                self._check_stopping()
                reply = ask(self.model, prompt, A0_SCHEMA, url=self.ollama_url)
                self._check_stopping()
            decision = reply.parsed["decision"] if reply.valid else None
            self._check_stopping()
            telemetry = {
                "t": self.get_clock().now().nanoseconds / 1e9,
                "phase": self.phase, "paused_ok": pw.ok, "model": self.model,
                "prompt": prompt, "raw": reply.raw, "decision": decision,
                "valid": reply.valid, "wall_s": reply.wall_s,
                "total_duration_s": reply.total_duration_s, "error": reply.error,
                "metadata_error": reply.metadata_error,
            }
            status = "invalid_reply"
            if decision is not None:
                self._check_stopping()
                status = self._send(decision)
            telemetry["dispatch_status"] = status
            message = String(data=json.dumps(telemetry))
            self._check_stopping()
            self.pub.publish(message)
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _fallback(self):
        """Endpoint navigation is not inference and has no /slm_decision message."""
        try:
            status = self._send(None)
            self._check_stopping()
            self.get_logger().info(f"Endpoint-only fallback dispatch: {status}")
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _send(self, decision: str | None, start: bool = False) -> str:
        """Report local invocation only; no goal acceptance/completion is implied."""
        self._check_stopping()
        pose = self._map_pose()
        if pose is None:
            return "missing_pose"
        x, y, yaw = pose
        positions = [(self.goal_x, self.goal_y)]
        wyaw = yaw
        if decision is not None:
            wx, wy, wyaw = decision_to_waypoint(
                decision, x, y, yaw, self.lookahead_m, self.offset_m, x_max=self.goal_x)
            if lane_change_allowed(wx, self.goal_x, self.final_approach_m):
                positions.insert(0, (wx, wy))
            else:
                wyaw = 0.0  # near the goal: finish on the endpoint alone
        goal = NavigateThroughPoses.Goal()
        self._check_stopping()
        stamp = self.get_clock().now().to_msg()
        # Both poses face +X (yaw 0): the waypoint is in corridor coordinates (waypoints.py).
        qz, qw = math.sin(wyaw / 2), math.cos(wyaw / 2)
        norm = math.hypot(qz, qw)
        poses = []
        for px, py in positions:
            ps = PoseStamped()
            self._check_stopping()
            ps.header.frame_id = self.goal_frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y = px, py
            ps.pose.orientation.z, ps.pose.orientation.w = qz / norm, qw / norm
            poses.append(ps)
        poses[-1].pose.orientation.x = 0.0
        poses[-1].pose.orientation.y = 0.0
        poses[-1].pose.orientation.z = 0.0
        poses[-1].pose.orientation.w = 1.0
        goal.poses = poses
        self._check_stopping()
        try:
            available = self.nav.wait_for_server(timeout_sec=1.0)
        except RuntimeError as exc:
            self._check_stopping()
            self.get_logger().warn(f"Nav2 server wait failed: {exc}")
            return "submission_error"
        self._check_stopping()
        if not available:
            self.get_logger().warn("navigate_through_poses action server not available")
            return "server_unavailable"
        self._check_stopping()
        if decision is None and not start:
            # Server waiting may have allowed TF or the crowd to change.
            pose = self._map_pose()
            if pose is None:
                return "missing_pose"
            with self._state_lock:
                people, frame = self.people, self._people_frame
            if people is None or frame != "map":
                return "invalid_people"
            if nearest(self._robot_frame(pose, people), self.radius_m) is not None:
                return "target_available"
        with self._state_lock:
            self._check_stopping()
            if decision is None and self._goal_attempted:
                return "already_attempted"
            # Consume initial fallback eligibility at invocation, not server readiness.
            # All production calls own busy/the tracked worker through this call.
            self._goal_attempted = True
        try:
            self.nav.send_goal_async(goal)
        except RuntimeError as exc:
            self._check_stopping()
            self.get_logger().warn(f"Nav2 goal submission failed: {exc}")
            return "submission_error"
        return "submitted"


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
