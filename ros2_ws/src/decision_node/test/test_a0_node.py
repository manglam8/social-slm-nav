"""A0 input, inference and navigation behavior against isolated ROS stubs."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from decision_node.ollama_client import Reply
from conftest import crowd, robot_tf


def run_worker(node, pending):
    node._tick()
    work = pending.pop()
    work["target"](*work["args"])


def telemetry(node):
    return json.loads(node.pub.publish.call_args.args[0].data)


@pytest.mark.parametrize("phase", [1, 2])
def test_invalid_reply_never_dispatches(dispatch, phase):
    module, node, clock, pending = dispatch
    node.phase = phase
    module.ask.side_effect = None
    module.ask.return_value = Reply("model", "prompt", "bad", None, False,
                                   0.2, None, None, None, error="invalid response")
    if phase == 1:
        node._tick()
    else:
        run_worker(node, pending)
    data = telemetry(node)
    assert data["dispatch_status"] == "invalid_reply"
    assert data["raw"] == "bad" and data["error"] == "invalid response"
    assert data["valid"] is False and data["decision"] is None
    assert node.nav.mock_calls == []
    assert not node.busy


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("outcome", ["server_unavailable", "send_error", "wait_error"])
def test_expected_nav_failures_have_telemetry_and_release_busy(dispatch, phase, outcome):
    module, node, clock, pending = dispatch
    node.phase = phase
    if outcome == "server_unavailable":
        node.nav.wait_for_server.side_effect = None
        node.nav.wait_for_server.return_value = False
    elif outcome == "send_error":
        node.nav.send_goal_async.side_effect = RuntimeError("controlled submit failure")
    else:
        node.nav.wait_for_server.side_effect = RuntimeError("controlled wait failure")
    if phase == 1:
        node._tick()
    else:
        run_worker(node, pending)
    data = telemetry(node)
    assert data["dispatch_status"] == (
        "server_unavailable" if outcome == "server_unavailable" else "submission_error")
    assert data["valid"] and data["decision"] == "LEFT" and data["error"] is None
    assert not node.busy
    if outcome == "send_error":
        node.nav.send_goal_async.assert_called_once()
    else:
        node.nav.send_goal_async.assert_not_called()
    assert all(call[0] in ("wait_for_server", "send_goal_async") for call in node.nav.mock_calls)


def test_metadata_error_is_telemetry_only_and_does_not_block_dispatch(dispatch):
    module, node, clock, pending = dispatch
    module.ask.side_effect = None
    module.ask.return_value = Reply(
        "model", "prompt", '{"decision":"RIGHT"}', {"decision": "RIGHT"},
        True, 0.1, None, 4, None, metadata_error="Invalid total_duration")
    run_worker(node, pending)
    data = telemetry(node)
    assert data["valid"] and data["decision"] == "RIGHT"
    assert data["error"] is None and data["metadata_error"] == "Invalid total_duration"
    assert data["dispatch_status"] == "submitted"
    node.nav.send_goal_async.assert_called_once()


def test_snapshot_survives_updates_and_busy_reservation_is_atomic(gate):
    module, node, clock, pending = gate
    node._on_people(crowd())
    transform = node._robot_frame

    def update_during_transform(pose, people):
        assert node.busy and not node._state_lock.locked()
        node._tick()  # Another tick cannot reserve an overlapping inference.
        node.tf_buffer.lookup_transform.return_value = robot_tf(20.0)
        node._on_people(crowd(30.0))
        assert pose[0] == 0.0 and people[0][1] == 3.0
        return transform(pose, people)

    node._robot_frame = update_during_transform
    node._tick()
    assert len(pending) == 1
    assert "3.0 m ahead" in pending[0]["args"][0]
    assert node.tf_buffer.lookup_transform.return_value.transform.translation.x == 20.0 and node.people[0][1] == 30.0


@pytest.mark.parametrize("phase, failure", [
    (phase, failure) for phase in (1, 2)
    for failure in ("prompt", "ask", "publish", "send")
] + [(2, "thread_start")])
def test_busy_released_on_exception(gate, monkeypatch, phase, failure):
    module, node, clock, pending = gate
    node.phase = phase
    node._on_people(crowd())
    error = RuntimeError("controlled failure")
    if failure == "prompt":
        monkeypatch.setattr(module, "a0_prompt", Mock(side_effect=error))
    elif failure == "thread_start":
        monkeypatch.setattr(module, "threading", NS(Thread=lambda **kw:
                            NS(start=Mock(side_effect=error))))
    elif failure == "ask":
        module.ask.side_effect = error
    elif failure == "publish":
        node.pub.publish.side_effect = error
    else:
        node._send.side_effect = error
    with pytest.raises(RuntimeError, match="controlled failure"):
        node._tick()
        work = pending.pop()
        work["target"](*work["args"])
    assert not node.busy


def test_a0_parameter_and_config_defaults(node_module, monkeypatch):
    cls = node_module.A0Node
    defaults = {}

    def declare(self, name, default=None, descriptor=None):
        defaults[name] = default
        if name in ("goal_x", "goal_y"):
            assert default is None and descriptor.dynamic_typing
            return NS(value=0.0)
        return NS(value=default)

    monkeypatch.setattr(cls, "declare_parameter", declare, raising=False)
    for name in ("create_subscription", "create_publisher", "create_timer"):
        monkeypatch.setattr(cls, name, Mock(), raising=False)
    node = cls()
    assert defaults["goal_x"] is None and defaults["goal_y"] is None
    assert node.goal_x == node.goal_y == 0.0
    assert defaults["goal_frame"] == node.goal_frame == "map"
    assert defaults["model"] == node.model == "llama3.2:3b"
    config = (Path(__file__).resolve().parents[4] / "configs" / "a0.yaml").read_text()
    assert 'goal_frame: "map"' in config
    assert 'model: "llama3.2:3b"' in config


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("state", ["missing_tf", "missing_people"])
def test_inputs_without_target_do_not_infer_or_dispatch(gate, phase, state):
    module, node, clock, pending = gate
    node.phase = phase
    if state == "missing_tf":
        node.tf_buffer.lookup_transform.side_effect = module.TransformException("missing")
    if state != "missing_people":
        node._on_people(NS(header=NS(frame_id="map"), people=[]) if state == "empty" else
                        crowd(16.0 if state == "outside_radius" else 3.0))
    node._tick()
    assert not pending and not node.busy
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()
    node._send.assert_not_called()


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("decision, side", [("LEFT", 0.8), ("RIGHT", -0.8), ("STRAIGHT", 0.0)])
@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -math.pi / 2])
def test_inference_dispatches_waypoint_then_endpoint(dispatch, phase, decision, side, yaw):
    module, node, clock, pending = dispatch
    node.phase = phase
    node.goal_x = 40.0  # far enough ahead that the lane change is allowed
    original = module.ask.side_effect

    def infer(*args, **kwargs):
        reply = original(*args, **kwargs)
        reply.parsed = {"decision": decision}
        # Preserve latest-pose dispatch after the inference snapshot.
        node.tf_buffer.lookup_transform.return_value = robot_tf(20.0, 4.0, yaw)
        return reply

    module.ask.side_effect = infer
    if phase == 1:
        node._tick()
        assert not pending
    else:
        run_worker(node, pending)
    goal = node.nav.send_goal_async.call_args.args[0]
    assert len(goal.poses) == 2
    waypoint, endpoint = goal.poses
    # Corridor coordinates: heading ignored, x capped at the goal, fixed lanes (waypoints.py).
    assert waypoint.pose.position.x == pytest.approx(min(20 + 3, node.goal_x))
    assert waypoint.pose.position.y == pytest.approx(side if side else 4.0)
    assert (endpoint.pose.position.x, endpoint.pose.position.y) == (node.goal_x, node.goal_y)
    for pose in goal.poses:
        assert pose.header.frame_id == "map"
        assert pose.header.stamp == "stamp"
        q = pose.pose.orientation
        expected_yaw = 0.0
        assert q.x == q.y == 0.0
        assert q.z == pytest.approx(math.sin(expected_yaw / 2))
        assert q.w == pytest.approx(math.cos(expected_yaw / 2))
        assert q.z ** 2 + q.w ** 2 == pytest.approx(1)
    data = telemetry(node)
    assert data["dispatch_status"] == "submitted"
    assert set(data) == {"t", "phase", "paused_ok", "model", "prompt", "raw", "decision",
                         "valid", "wall_s", "total_duration_s", "error", "metadata_error",
                         "dispatch_status"}
    module.PausedWorld.assert_called_once_with("world", enabled=(phase == 1))
    assert not node.busy


def test_dispatch_without_pose_never_constructs_goal(dispatch):
    module, node, clock, pending = dispatch
    node.tf_buffer.lookup_transform.side_effect = module.TransformException("missing")
    assert node._send("LEFT") == "missing_pose"
    module.NavigateThroughPoses.Goal.assert_not_called()
    node.nav.wait_for_server.assert_not_called()
    node.nav.send_goal_async.assert_not_called()


@pytest.mark.parametrize("fails", [False, True])
def test_phase_one_resumes_world_after_inference(gate, monkeypatch, fails):
    # Exercise the real context manager with only its Gazebo operation mocked.
    import importlib.util
    path = Path(__file__).resolve().parents[2] / "run_harness/run_harness/world_control.py"
    spec = importlib.util.spec_from_file_location("world_control_under_test", path)
    world = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(world)
    pause = Mock(return_value=True)
    monkeypatch.setattr(world, "set_paused", pause)
    module, node, clock, pending = gate
    monkeypatch.setattr(module, "PausedWorld", world.PausedWorld)
    node.phase = 1
    node._on_people(crowd())
    infer = module.ask.side_effect

    def while_paused(*args, **kwargs):
        pause.assert_called_once_with("world", True)
        if fails:
            raise RuntimeError("inference failed")
        return infer(*args, **kwargs)

    module.ask.side_effect = while_paused
    if fails:
        with pytest.raises(RuntimeError, match="inference failed"):
            node._tick()
        node._send.assert_not_called()
    else:
        node._tick()
        node._send.assert_called_once_with("LEFT")
    assert pause.call_args_list == [(("world", True),), (("world", False),)]
    assert not pending and not node.busy
