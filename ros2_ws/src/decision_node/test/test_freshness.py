"""Deterministic diagnostics and node wiring tests with no ROS runtime or threads."""
import importlib.util
import json
from pathlib import Path
import sys
import threading
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

from decision_node.freshness import decision_expiry, inference_diagnostics
from decision_node.ollama_client import Reply


@pytest.mark.parametrize("completed, expected", [(11.5, (1.5, False)),
                                                  (12.0, (2.0, False)),
                                                  (12.5, (2.5, True))])
def test_monotonic_elapsed_and_strict_threshold(completed, expected):
    assert inference_diagnostics(2, 10.0, completed, 2.0) == expected


def test_phase_one_has_no_age_or_outdated_flag():
    assert inference_diagnostics(1, None, None, 2.0) == (None, False)
    assert inference_diagnostics(1, 10.0, 1000.0, 2.0) == (None, False)


@pytest.fixture
def node_module(monkeypatch):
    """Load the real node code against isolated import stubs; restore on teardown."""
    exports = {
        "rclpy": {},
        "rclpy.exceptions": {"InvalidHandle": type("InvalidHandle", (Exception,), {})},
        "rcl_interfaces": {},
        "rcl_interfaces.msg": {"ParameterDescriptor": SimpleNamespace},
        "rclpy.action": {"ActionClient": Mock()},
        "rclpy.node": {"Node": type("Node", (), {"__init__": lambda self, name: None})},
        "geometry_msgs": {}, "geometry_msgs.msg": {"PoseStamped": Mock(side_effect=lambda: SimpleNamespace(
            header=SimpleNamespace(frame_id="", stamp=None),
            pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                 orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))))},
        "nav2_msgs": {}, "nav2_msgs.action": {"NavigateThroughPoses": Mock()},
        "nav_msgs": {}, "nav_msgs.msg": {"Odometry": Mock()},
        "people_msgs": {}, "people_msgs.msg": {"People": Mock()},
        "std_msgs": {}, "std_msgs.msg": {"String": SimpleNamespace},
        "run_harness": {}, "run_harness.world_control": {"PausedWorld": Mock()},
    }
    for name, attributes in exports.items():
        stub = ModuleType(name)
        stub.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / "decision_node" / "a0_node.py"
    spec = importlib.util.spec_from_file_location("a0_diagnostics_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_a0_parameter_and_config_defaults(node_module, monkeypatch):
    cls = node_module.A0Node
    defaults = {}

    def declare(self, name, default=None, descriptor=None):
        defaults[name] = default
        if name in ("goal_x", "goal_y"):
            assert default is None and descriptor.dynamic_typing
            return SimpleNamespace(value=0.0)
        return SimpleNamespace(value=default)

    monkeypatch.setattr(cls, "declare_parameter", declare, raising=False)
    for name in ("create_subscription", "create_publisher", "create_timer"):
        monkeypatch.setattr(cls, name, Mock(), raising=False)
    node = cls()
    assert defaults["goal_x"] is None and defaults["goal_y"] is None
    assert node.goal_x == node.goal_y == 0.0
    assert defaults["goal_frame"] == node.goal_frame == "map"
    assert node.enforce_input_freshness is False
    assert node.enforce_decision_expiry is False
    assert defaults["model"] == node.model == "qwen2.5:0.5b"
    config = (Path(__file__).resolve().parents[4] / "configs" / "a0.yaml").read_text()
    assert 'goal_frame: "map"' in config
    assert "enforce_input_freshness: false" in config
    assert "enforce_decision_expiry: false" in config
    assert 'model: "qwen2.5:0.5b"' in config


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("valid", [True, False])
@pytest.mark.parametrize("elapsed", [1.5, 2.0, 3.0])
def test_tick_to_telemetry_preserves_dispatch(node_module, monkeypatch, phase, valid, elapsed):
    module = node_module
    node = module.A0Node.__new__(module.A0Node)
    node.phase, node.interval_s = phase, 2.0
    node.pose = (0.0, 0.0, 0.0, 0.0)
    node.people = ((0, 3.0, 0.0, -1.0, 0.0),)
    node.odom_received = node.people_received = 100.0
    node._odom_frames = ("map", "base_link")
    node._people_frame = "map"
    node.max_input_age_s = 2.0
    node.max_decision_age_s = 2.0
    node.enforce_input_freshness = True
    node.enforce_decision_expiry = True
    node._state_lock = threading.Lock()
    node._stopping = threading.Event()
    node._worker = None
    node.goal_frame = "map"
    node.radius_m, node.busy = 10.0, False
    node.world, node.model, node.ollama_url = "world", "model", "http://unused"
    node.pub, node._send = Mock(), Mock()
    # ROS timestamps are deliberately unrelated to monotonic elapsed time.
    node.get_clock = Mock(return_value=SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=900_000_000_000)))
    clock = SimpleNamespace(now=100.0)
    monotonic = Mock(side_effect=lambda: clock.now)
    monkeypatch.setattr(module, "time", SimpleNamespace(monotonic=monotonic))

    def dispatch(decision, scene_started):
        age, expired = decision_expiry(
            phase, scene_started, monotonic() if phase == 2 else None,
            node.max_decision_age_s)
        return ("expired" if expired else "submitted"), age

    node._send.side_effect = dispatch

    original_robot_frame = node._robot_frame

    def capture_scene(pose, people):
        # Ensure timing starts before reading the scene, not in the worker.
        assert monotonic.call_count == 1
        result = original_robot_frame(pose, people)
        clock.now += 0.25  # Prompt construction/scene processing is included.
        return result

    node._robot_frame = capture_scene
    paused = SimpleNamespace(ok=True)
    context = Mock()
    context.__enter__ = Mock(return_value=paused)
    context.__exit__ = Mock(return_value=False)
    module.PausedWorld.return_value = context
    error = None if valid else "HTTP request failed: timeout"
    reply = Reply("model", "unused", '{"decision":"LEFT"}' if valid else "",
                  {"decision": "LEFT"} if valid else None, valid,
                  0.5, 0.4 if valid else None, None, None, error=error)

    def infer(*args, **kwargs):
        clock.now = 100.0 + elapsed
        return reply

    monkeypatch.setattr(module, "ask", Mock(side_effect=infer))
    pending = []

    def make_thread(*, target, args, daemon):
        assert daemon
        return SimpleNamespace(start=lambda: pending.append((target, args)),
                               is_alive=lambda: node.busy)

    monkeypatch.setattr(module, "threading", SimpleNamespace(Thread=make_thread))
    node._tick()
    if phase == 2:
        assert node.busy and not node.pub.publish.called
        assert len(pending) == 1
        target, args = pending[0]
        assert args[1] == 100.0
        clock.now += 0.25  # Deterministic worker scheduling delay, no real thread.
        target(*args)
    else:
        assert not pending  # Phase 1 remains synchronous.

    data = json.loads(node.pub.publish.call_args.args[0].data)
    expected_age = elapsed if phase == 2 else None
    assert data == {
        "metadata_error": None,
        "t": 900.0, "phase": phase, "paused_ok": True, "model": "model",
        "prompt": module.ask.call_args.args[1], "raw": reply.raw,
        "decision": "LEFT" if valid else None, "valid": valid,
        "wall_s": reply.wall_s, "total_duration_s": reply.total_duration_s,
        "error": error, "inference_age_s": expected_age,
        "decision_outdated": phase == 2 and elapsed > node.interval_s,
        "dispatch_status": ("invalid_reply" if not valid else
                            "expired" if phase == 2 and elapsed > 2.0 else "submitted"),
        "dispatch_check_age_s": elapsed if valid and phase == 2 else None,
    }
    module.PausedWorld.assert_called_once_with("world", enabled=(phase == 1))
    assert monotonic.call_count == ((3 if valid else 2) if phase == 2 else 1)
    if valid:
        node._send.assert_called_once_with("LEFT", 100.0 if phase == 2 else None)
    else:
        node._send.assert_not_called()
    assert not node.busy
