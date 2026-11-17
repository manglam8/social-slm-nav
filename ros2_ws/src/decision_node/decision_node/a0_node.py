"""A0 decision node (T1.9): one-line prompt, one-word answer, waypoint to Nav2.

Starting point only. Assumptions to verify in Week 1 and log in DECISIONS.md:
- pedestrians arrive as people_msgs/People (what nav2_social_costmap_plugin reads);
  if HuNavSim publishes something else, add a relay node (T1.6);
- pedestrian positions and velocities are expressed in map; robot pose comes
  from the latest available map -> base_link TF;
- the Gazebo world name below matches `ign service -l | grep control`.
"""
from __future__ import annotations

from contextlib import ExitStack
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
from rclpy.exceptions import InvalidParameterTypeException, InvalidParameterValueException
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from decision_node.ollama_client import A0_SCHEMA, ask
from decision_node.prompts import Person, a0_prompt, a1_prompt, a2_prompt, nearest
from decision_node.features import RobotState, PedestrianState, assemble_a1_features
from decision_node.a1_runtime import A1Runtime, A1Unavailable, velocity_in_map
from decision_node.a2_history import PedestrianHistory, VerifiedPublisherRun
from decision_node.a2_runtime import A2Runtime
from decision_node.waypoints import decision_to_waypoint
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
        self.model = p("model", "qwen2.5:0.5b").value
        self.interval_s = p("interval_s", 2.0).value          # starting value
        self.radius_m = p("radius_m", 10.0).value             # starting value
        self.lookahead_m = p("lookahead_m", 3.0).value        # starting value
        self.offset_m = p("offset_m", 0.8).value              # starting value
        self.phase = p("phase", 1).value                      # 1 = pause world, 2 = moving
        self.world = p("world_name", "TODO_world_name").value
        self.goal_frame = p("goal_frame", "map").value
        # Dynamic declarations allow NOT_SET and both integer/double overrides.
        # Coordinates are required at startup; zero is a valid explicit value.
        try:
            self.prompt_stage = p("prompt_stage", "A0",
                                  ParameterDescriptor(read_only=True)).value
            if self.prompt_stage not in ("A0", "A1", "A2"):
                raise ValueError("prompt_stage must be A0, A1 or A2")
            if self.prompt_stage in ("A1", "A2"):
                def a1_parameter(name, default):
                    return p(name, default, ParameterDescriptor(read_only=True)).value

                # Publisher verification is explicit and never inferred from stamps.
                self._a1 = A1Runtime(
                    contract=a1_parameter("a1_input_contract", "unverified"),
                    max_age_s=a1_parameter("a1_max_observation_age_s", 0.5),
                    history_size=a1_parameter("a1_history_size", 100),
                    capture_names=self.prompt_stage == "A2")
                self.a1_odom_topic = a1_parameter("a1_odom_topic", "")
                self.a1_horizon_s = a1_parameter("a1_prediction_horizon_s", 10.0)
                if not isinstance(self.a1_odom_topic, str) or not self.a1_odom_topic.strip():
                    raise ValueError("a1_odom_topic requires an explicit odometry topic")
                if (type(self.a1_horizon_s) not in (int, float)
                        or not math.isfinite(self.a1_horizon_s) or self.a1_horizon_s < 0):
                    raise ValueError("a1_prediction_horizon_s must be finite and nonnegative")
                if (type(self.radius_m) not in (int, float)
                        or not math.isfinite(self.radius_m) or self.radius_m < 0):
                    raise ValueError("A1 radius_m must be finite and nonnegative")
                if self.phase != 2:
                    raise ValueError("A1 requires phase=2; paused HuNavSim is unsupported")
                if self.get_parameter("use_sim_time").value is not True:
                    raise ValueError("A1 requires use_sim_time=true")
                if self.prompt_stage == "A2":
                    self._configure_a2(a1_parameter)
            if self.goal_frame != "map":
                raise ValueError("goal_frame must equal map")
            for name in ("goal_x", "goal_y"):
                value = p(name, None, ParameterDescriptor(dynamic_typing=True)).value
                if value is None:
                    raise ValueError(f"{name} is required; supply a finite numeric coordinate")
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f"{name} must be a finite numeric coordinate")
                setattr(self, name, float(value))
        except (ValueError, InvalidParameterTypeException, InvalidParameterValueException):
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
        if self.prompt_stage in ("A1", "A2"):
            # main() cannot clean up a constructor that never returned a node.
            with ExitStack() as cleanup:
                cleanup.callback(self.destroy_node)
                try:
                    self._create_ros_entities(people_topic, cleanup)
                except BaseException:
                    self._stopping.set()
                    raise
                cleanup.pop_all()
        else:
            self._create_ros_entities(people_topic)

    def _configure_a2(self, parameter):
        def duration(name, default):
            value = parameter(name, default)
            if type(value) not in (int, float) or not 1e-9 <= value <= 60:
                raise ValueError(f"{name} must be between one nanosecond and 60 seconds")
            return int(value * 1e9)

        self._a2_contract = parameter("a2_identity_contract", "unverified")
        self._a2_source = parameter("a2_identity_source", "")
        if self._a2_contract not in ("unverified", "verified_names"):
            raise ValueError("a2_identity_contract must be unverified or verified_names")
        if (type(self._a2_source) is not str
                or (self._a2_contract == "verified_names" and not self._a2_source.strip())):
            raise ValueError("a2_identity_source requires an explicit verified source")
        window = duration("a2_history_window_s", 2.0)
        self._a2_min_span = duration("a2_min_history_span_s", 0.1)
        if self._a2_min_span > window:
            raise ValueError("a2_min_history_span_s must not exceed a2_history_window_s")
        self._a2 = A2Runtime(PedestrianHistory(
            window_ns=window, max_gap_ns=duration("a2_max_observation_gap_s", 0.5),
            max_samples_per_person=parameter("a2_max_samples_per_person", 32),
            max_people=parameter("a2_max_people", 32),
            max_total_samples=parameter("a2_max_total_samples", 512),
            max_name_length=parameter("a2_max_name_length", 128),
            wall_now=self._a1.wall_now,
        ))

    def _create_ros_entities(self, people_topic, cleanup=None):
        """Keep A0 entity creation unchanged; unwind partial A1 startup on failure."""
        self.tf_buffer = Buffer(node=self)
        if cleanup is not None:
            # Buffer owns a separate ROS clock-jump registration in Humble.
            cleanup.callback(self.tf_buffer.jump_handle.unregister)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        if cleanup is not None:
            cleanup.callback(self.tf_listener.unregister)
        if self.prompt_stage in ("A1", "A2"):
            from nav_msgs.msg import Odometry
            from rclpy.clock import JumpThreshold
            from rclpy.duration import Duration
            self._a1_jump_handle = self.get_clock().create_jump_callback(
                JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                              on_clock_change=True),
                post_callback=self._on_a1_clock_jump)
            if cleanup is not None:
                cleanup.callback(self._a1_jump_handle.unregister)
            self.create_subscription(Odometry, self.a1_odom_topic, self._on_a1_odometry, 10)
        if self.prompt_stage == "A2":
            self.create_subscription(People, people_topic, self._on_a2_people, 10)
            if self._a2_contract == "verified_names":
                self.create_timer(0.05, self._sample_a2)
        else:
            self.create_subscription(People, people_topic, self._on_people, 10)
        self.pub = self.create_publisher(String, "slm_decision", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        if cleanup is not None:
            cleanup.callback(self.nav.destroy)
        self.create_timer(self.interval_s, self._tick)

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
        if getattr(self, "prompt_stage", "A0") == "A1":
            self._accept_a1("accept_people", msg)
            return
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
        if getattr(self, "prompt_stage", "A0") in ("A1", "A2"):
            self._tick_a1()
            return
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
            target = nearest(self._robot_frame(pose, people), self.radius_m)
            if target is None:
                with self._state_lock:
                    if self._goal_attempted:
                        return
                action, args = self._fallback, ()
            else:
                action, args = self._decide, (a0_prompt(target),)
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

    def _a1_warn(self, exc):
        if not self._stopping.is_set():
            self.get_logger().warn(f"Skipping A1 operation: {exc}", throttle_duration_sec=5.0)

    def _on_a1_clock_jump(self, jump):
        with self._state_lock:
            self._a1.reset()
            self._sync_a2_epoch_locked()

    def _on_a1_odometry(self, msg):
        self._accept_a1("accept_odometry", msg)
        if getattr(self, "_a2", None) is not None:
            self._sample_a2()

    def _verified_a2_run(self, message_info) -> VerifiedPublisherRun | None:
        """Return the current verified run for this message, or None.

        A resolver must bind the actual publisher and independently identify
        the run boundary. This deployment has no verified resolver.
        """
        return None

    def _on_a2_people(self, msg: People, message_info=None):
        if self._stopping.is_set():
            return
        context = None
        if self._a2_contract == "verified_names" and message_info is not None:
            verified = self._verified_a2_run(message_info)
            if type(verified) is VerifiedPublisherRun and verified.publisher == self._a2_source:
                context = verified
        try:
            with self._state_lock:
                self._check_stopping()
                self._a2.set_context(context)
                try:
                    self._a1.accept_people(msg, self._a1_now(), context=context)
                finally:
                    self._sync_a2_epoch_locked()
                self._a2.observe_people(self._a1)
        except A1Unavailable as exc:
            self._a1_warn(exc)
            return
        except _InferenceStopped:
            return
        self._sample_a2()

    def _sync_a2_epoch_locked(self):
        a2 = getattr(self, "_a2", None)
        if a2 is not None:
            a2.sync_epoch(self._a1)

    def _a1_now(self):
        """Called with the state lock held; clock-domain changes revoke inputs."""
        if self.get_parameter("use_sim_time").value is not True:
            self._a1.reset()
            raise A1Unavailable("A1 requires use_sim_time=true")
        return self.get_clock().now().nanoseconds

    def _accept_a1(self, method, msg):
        if self._stopping.is_set():
            return
        try:
            with self._state_lock:
                try:
                    getattr(self._a1, method)(msg, self._a1_now())
                finally:
                    self._sync_a2_epoch_locked()
        except A1Unavailable as exc:
            self._a1_warn(exc)

    def _check_a1_scene(self, scene, request=None):
        self._check_stopping()
        with self._state_lock:
            self._check_scene_locked(scene, request)

    def _check_scene_locked(self, scene, request=None):
        try:
            now = self._a1_now()
            self._a1.check_scene(scene, now)
        finally:
            self._sync_a2_epoch_locked()
        if request is not None:
            self._a2.check(request, self._a1.people_identity, now)
        return now

    def _a1_scene_locked(self):
        try:
            return self._a1.scene(self._a1_now())
        finally:
            self._sync_a2_epoch_locked()

    def _a1_selection(self):
        self._check_stopping()
        with self._state_lock:
            scene = self._a1_scene_locked()
        return self._a1_select_scene(scene)

    def _a1_select_scene(self, scene):
        # Never substitute latest TF: Time zero is excluded by stamp validation.
        stamp = rclpy.time.Time(nanoseconds=scene.stamp_ns,
                                clock_type=self.get_clock().clock_type)
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", stamp)
            if tf.header.frame_id != "map" or tf.child_frame_id != "base_link":
                raise ValueError("unexpected observation TF frame IDs")
            t = tf.transform.translation
            if not all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                raise ValueError("nonfinite observation TF translation")
            if tf.transform.rotation.x != 0 or tf.transform.rotation.y != 0:
                raise ValueError("A1 requires planar TF rotation")
            pose = t.x, t.y, _yaw(tf.transform.rotation)
            robot_people = self._robot_frame(pose, scene.people)
            if any(not all(math.isfinite(v) for v in (p.x, p.y, p.vx, p.vy))
                   or not math.isfinite(math.hypot(p.x, p.y)) for p in robot_people):
                raise ValueError("unrepresentable robot-relative pedestrian state")
            target = nearest(robot_people, self.radius_m)
            self._check_a1_scene(scene)
            return scene, pose, target
        except (TransformException, ValueError, TypeError, AttributeError, OverflowError) as exc:
            raise A1Unavailable(f"observation-time TF/selection unavailable: {exc}") from exc

    def _a1_features(self, scene, pose, target):
        vx, vy = velocity_in_map(*scene.velocity_base, pose[2])
        robot = RobotState(pose[0], pose[1], vx, vy, pose[2])
        # pid indexes the original map record in this immutable snapshot.
        _, px, py, pvx, pvy = scene.people[target.pid]
        return assemble_a1_features(robot, PedestrianState(px, py, pvx, pvy),
                                    prediction_horizon_s=self.a1_horizon_s)

    def _sample_a2(self):
        """Try the latest exact pair independently of inference and its busy flag."""
        try:
            with self._state_lock:
                self._check_stopping()
                if not self._a2.pending(self._a1.people_identity):
                    return
                if self._a1.wall_now() > self._a1.people[2]:
                    self._a2.discard_pending()
                    return
                scene = self._a1_scene_locked()
            _, pose, target = self._a1_select_scene(scene)
            if target is not None:
                self._a1_features(scene, pose, target)
            with self._state_lock:
                self._check_stopping()
                if scene.identity is self._a1.people_identity:
                    now = self._check_scene_locked(scene)
                    self._a2.accept(scene, target.pid if target is not None else None, now)
        except (A1Unavailable, _InferenceStopped, ValueError, OverflowError):
            # Reattempt pending pairs/TF only within A1's scene freshness bounds.
            return

    def _tick_a1(self):
        if self._stopping.is_set():
            return
        if self.prompt_stage == "A2":
            self._sample_a2()
        with self._state_lock:
            if (self._stopping.is_set() or self.busy
                    or (self._worker is not None and self._worker.is_alive())):
                return
            self.busy = True
        handed_off = False
        request = None
        try:
            scene, pose, target = self._a1_selection()
            if target is None:
                with self._state_lock:
                    if self._goal_attempted:
                        return
                action, args = self._fallback, (scene,)
            else:
                features = self._a1_features(scene, pose, target)
                if self.prompt_stage == "A2":
                    with self._state_lock:
                        now = self._check_scene_locked(scene)
                        history, request = self._a2.capture(scene, target.pid, now)
                    if history and history[-1].stamp_ns - history[0].stamp_ns < self._a2_min_span:
                        request = None
                    prompt = a2_prompt(features=features, history=history, scene_stamp_ns=scene.stamp_ns,
                                       min_span_ns=self._a2_min_span)
                else:
                    prompt = a1_prompt(features=features, flow_side=None)
                action, args = self._decide, (prompt, scene)
                if request is not None:
                    args += (request,)
            self._check_a1_scene(scene)
            with self._state_lock:
                if self._stopping.is_set():
                    return
                if request is not None:
                    self._check_scene_locked(scene, request)
                self._worker = threading.Thread(target=action, args=args, daemon=True)
                try:
                    self._worker.start()
                except RuntimeError:
                    self._worker = None
                    raise
                handed_off = True
        except (A1Unavailable, ValueError, OverflowError) as exc:
            self._a1_warn(exc)
        except _InferenceStopped:
            pass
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
            if getattr(self, "_a2", None) is not None:
                self._a2.set_context(None)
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

    def _decide(self, prompt: str, scene=None, request=None):
        try:
            self._check_stopping()
            with PausedWorld(self.world, enabled=(self.phase == 1)) as pw:
                self._check_stopping()
                if scene is not None:
                    self._check_a1_scene(scene, request)
                reply = ask(self.model, prompt, A0_SCHEMA, url=self.ollama_url)
                if scene is not None:
                    self._check_a1_scene(scene, request)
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
                if request is not None:
                    status = self._send(decision, scene, request)
                else:
                    status = self._send(decision) if scene is None else self._send(decision, scene)
            telemetry["dispatch_status"] = status
            message = String(data=json.dumps(telemetry))
            self._check_stopping()
            self.pub.publish(message)
        except A1Unavailable as exc:
            self._a1_warn(exc)
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _fallback(self, scene=None):
        """Endpoint navigation is not inference and has no /slm_decision message."""
        try:
            status = self._send(None) if scene is None else self._send(None, scene)
            self._check_stopping()
            self.get_logger().info(f"Endpoint-only fallback dispatch: {status}")
        except A1Unavailable as exc:
            self._a1_warn(exc)
        except _InferenceStopped:
            pass
        finally:
            with self._state_lock:
                self.busy = False

    def _send(self, decision: str | None, scene=None, request=None) -> str:
        """Report local invocation only; no goal acceptance/completion is implied."""
        self._check_stopping()
        if scene is not None:
            self._check_a1_scene(scene, request)
        pose = self._map_pose()
        if pose is None:
            return "missing_pose"
        x, y, yaw = pose
        positions = [(self.goal_x, self.goal_y)]
        wyaw = yaw
        if decision is not None:
            wx, wy, wyaw = decision_to_waypoint(
                decision, x, y, yaw, self.lookahead_m, self.offset_m)
            positions.insert(0, (wx, wy))
        goal = NavigateThroughPoses.Goal()
        self._check_stopping()
        stamp = self.get_clock().now().to_msg()
        # Preserve avoidance heading; the corridor endpoint must face +X (yaw 0).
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
        if scene is not None:
            self._check_a1_scene(scene, request)
        if not available:
            self.get_logger().warn("navigate_through_poses action server not available")
            return "server_unavailable"
        self._check_stopping()
        if decision is None:
            # Server waiting may have allowed TF or the crowd to change.
            pose = self._map_pose()
            if pose is None:
                return "missing_pose"
            if scene is not None:
                fresh_scene, _, target = self._a1_selection()
                self._check_a1_scene(fresh_scene)
                if target is not None:
                    return "target_available"
                scene = fresh_scene
            else:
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
            if scene is not None:
                self._check_scene_locked(scene, request)
                if (decision is None and self.prompt_stage == "A2"
                        and scene.identity is not self._a1.people_identity):
                    return "superseded_scene"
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
