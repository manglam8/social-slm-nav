"""Phase-2 expiry tests using controlled clocks and mocked Nav2 action calls."""
import json
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from decision_node.freshness import decision_expiry, validate_decision_age_limit
from decision_node.ollama_client import Reply
from test_freshness import node_module
from test_sensor_freshness import crowd, gate, odom


@pytest.mark.parametrize("age, expired", [(1.5, False), (2.0, False), (2.5, True)])
def test_expiry_boundary(age, expired):
    assert decision_expiry(2, 100.0, 100.0 + age, 2.0) == (age, expired)


def test_phase_one_is_exempt():
    assert decision_expiry(1, None, None, 2.0) == (None, False)


@pytest.mark.parametrize("value", [0, -1, True, False, float("nan"), float("inf"),
                                   -float("inf"), None, "2"])
def test_invalid_limits(value):
    with pytest.raises(ValueError, match="max_decision_age_s"):
        validate_decision_age_limit(value)


@pytest.mark.parametrize("value", [0.1, 2, 2.0])
def test_valid_limits(value):
    validate_decision_age_limit(value)


@pytest.fixture
def dispatch(gate):
    module, node, clock, pending = gate
    node._send = module.A0Node._send.__get__(node)
    node.lookahead_m, node.offset_m = 3.0, 0.8
    node.nav = Mock()
    node.get_clock = Mock(return_value=NS(
        now=lambda: NS(nanoseconds=int(clock.now * 1e9), to_msg=lambda: "stamp")))
    node._on_odom(odom())
    node._on_people(crowd())

    def unlocked_wait(**kwargs):
        assert not node._state_lock.locked()
        return True

    def unlocked_submit(goal):
        assert not node._state_lock.locked()
        return NS(done=lambda: False, result=Mock())  # Still pending, not accepted.

    node.nav.wait_for_server.side_effect = unlocked_wait
    node.nav.send_goal_async.side_effect = unlocked_submit
    node.pub.publish.side_effect = lambda msg: assert_unlocked(node)
    return gate


def assert_unlocked(node):
    assert not node._state_lock.locked()


def run_worker(node, pending):
    node._tick()
    work = pending.pop()
    work["target"](*work["args"])


def telemetry(node):
    return json.loads(node.pub.publish.call_args.args[0].data)


@pytest.mark.parametrize("freshness", [False, True])
@pytest.mark.parametrize("expiry", [False, True])
@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("stale", [False, True])
def test_independent_enforcement_flags_and_telemetry(dispatch, freshness, expiry, phase, stale):
    module, node, clock, pending = dispatch
    node.enforce_input_freshness = freshness
    node.enforce_decision_expiry = expiry
    node.phase = phase
    if stale:
        node.odom_received = node.people_received = 7.0
    reply = Reply("model", "prompt", '{"decision":"LEFT"}', {"decision": "LEFT"},
                  True, 3.0, None, None, None)
    module.ask.side_effect = lambda *args, **kwargs: (setattr(clock, "now", 13.0), reply)[1]
    node._tick()
    if freshness and stale:
        assert not pending and not node.busy
        module.ask.assert_not_called()
        module.PausedWorld.assert_not_called()
        node.nav.send_goal_async.assert_not_called()
        node.pub.publish.assert_not_called()
        return
    if phase == 2:
        assert node.busy and len(pending) == 1
        work = pending.pop()
        work["target"](*work["args"])
    else:
        assert not pending
    expired = expiry and phase == 2
    data = telemetry(node)
    assert data["dispatch_status"] == ("expired" if expired else "submitted")
    assert data["dispatch_check_age_s"] == (3.0 if phase == 2 else None)
    assert data["inference_age_s"] == (3.0 if phase == 2 else None)
    assert data["decision_outdated"] is (phase == 2)
    assert data["valid"] is True and data["decision"] == "LEFT"
    assert node.nav.send_goal_async.call_count == (0 if expired else 1)
    assert node.nav.send_goal_async.call_count == (0 if expired else 1)
    module.PausedWorld.assert_called_once_with("world", enabled=(phase == 1))
    assert not node.busy


@pytest.mark.parametrize("expiry", [False, True])
def test_flag_controls_expiry_after_server_wait(dispatch, expiry):
    module, node, clock, pending = dispatch
    node.enforce_decision_expiry = expiry

    def wait(**kwargs):
        clock.now = 13.0
        return True

    node.nav.wait_for_server.side_effect = wait
    status, age = node._send("LEFT", 10.0)
    assert (status, age) == ("expired" if expiry else "submitted", 3.0)
    assert node.nav.send_goal_async.call_count == (0 if expiry else 1)


@pytest.mark.parametrize("expiry", [False, True])
def test_dispatch_without_pose_never_constructs_goal(dispatch, expiry):
    module, node, clock, pending = dispatch
    node.enforce_decision_expiry = expiry
    node.pose = None
    assert node._send("LEFT", 10.0) == ("missing_pose", 0.0)
    module.NavigateThroughPoses.Goal.assert_not_called()
    node.nav.wait_for_server.assert_not_called()
    node.nav.send_goal_async.assert_not_called()


@pytest.mark.parametrize("age, status", [(1.5, "submitted"), (2.0, "submitted"),
                                       (2.5, "expired")])
def test_real_dispatch_boundaries_and_preserved_telemetry(dispatch, age, status):
    module, node, clock, pending = dispatch
    reply = Reply("model", "prompt", '{"decision":"LEFT"}', {"decision": "LEFT"},
                  True, 0.2, 0.1, None, None)

    def infer(*args, **kwargs):
        assert not node._state_lock.locked()
        clock.now = 10.0 + age
        return reply

    module.ask.side_effect = infer
    run_worker(node, pending)
    data = telemetry(node)
    assert data == {
        "metadata_error": None,
        "t": 10.0 + age, "phase": 2, "paused_ok": True, "model": "model",
        "prompt": module.ask.call_args.args[1], "raw": reply.raw,
        "decision": "LEFT", "valid": True, "wall_s": 0.2,
        "total_duration_s": 0.1, "error": None, "inference_age_s": age,
        "decision_outdated": age > 2.0, "dispatch_status": status,
        "dispatch_check_age_s": age,
    }
    if status == "submitted":
        assert [call[0] for call in node.nav.mock_calls] == ["wait_for_server", "send_goal_async"]
        node.nav.send_goal_async.assert_called_once()
    else:
        node.nav.wait_for_server.assert_not_called()
        node.nav.send_goal_async.assert_not_called()
    assert not node.busy


def test_expires_during_server_wait_preserves_completion_times(dispatch):
    module, node, clock, pending = dispatch

    def wait(**kwargs):
        assert_unlocked(node)
        clock.now = 12.5
        return True

    node.nav.wait_for_server.side_effect = wait
    run_worker(node, pending)
    data = telemetry(node)
    assert data["dispatch_status"] == "expired"
    assert data["dispatch_check_age_s"] == 2.5
    assert data["t"] == 10.0 and data["inference_age_s"] == 0.0
    node.nav.send_goal_async.assert_not_called()
    assert not node.busy


def test_preparation_scheduling_and_goal_processing_count(dispatch):
    module, node, clock, pending = dispatch
    transform = node._robot_frame

    def prepare(pose, people):
        clock.now += 0.25
        return transform(pose, people)

    node._robot_frame = prepare
    node._tick()
    assert pending[0]["args"][1] == 10.0
    clock.now += 0.5  # Controlled scheduling delay.
    goal_factory = module.NavigateThroughPoses.Goal

    def prepare_goal():
        clock.now += 1.5
        return Mock()

    goal_factory.side_effect = prepare_goal
    work = pending.pop()
    work["target"](*work["args"])
    data = telemetry(node)
    assert data["inference_age_s"] == 0.75
    assert data["dispatch_check_age_s"] == 2.25
    assert data["dispatch_status"] == "expired"
    node.nav.send_goal_async.assert_not_called()
    assert not node.busy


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
    assert data["dispatch_check_age_s"] is None
    assert data["raw"] == "bad" and data["error"] == "invalid response"
    assert data["valid"] is False and data["decision"] is None
    assert node.nav.mock_calls == []
    assert not node.busy


def test_phase_one_remains_synchronous_and_exempt(dispatch):
    module, node, clock, pending = dispatch
    node.phase = 1
    original = module.ask.side_effect

    def infer(*args, **kwargs):
        clock.now += 100.0
        return original(*args, **kwargs)

    module.ask.side_effect = infer
    node._tick()
    assert not pending and not node.busy
    data = telemetry(node)
    assert data["dispatch_status"] == "submitted"
    assert data["dispatch_check_age_s"] is None
    assert data["inference_age_s"] is None and not data["decision_outdated"]
    node.nav.send_goal_async.assert_called_once()


@pytest.mark.parametrize("limit, diagnostic, status", [
    (3.0, True, "submitted"), (1.0, False, "expired"),
])
def test_diagnostic_and_dispatch_thresholds_are_independent(dispatch, limit, diagnostic, status):
    module, node, clock, pending = dispatch
    node.max_decision_age_s = limit
    elapsed = 2.5 if diagnostic else 1.5
    original = module.ask.side_effect

    def infer(*args, **kwargs):
        clock.now += elapsed
        return original(*args, **kwargs)

    module.ask.side_effect = infer
    run_worker(node, pending)
    data = telemetry(node)
    assert data["decision_outdated"] == diagnostic
    assert data["dispatch_status"] == status


@pytest.mark.parametrize("elapsed, status", [(1.0, "submitted"), (3.0, "expired")])
def test_scene_updates_do_not_reset_age_or_independently_block(dispatch, elapsed, status):
    module, node, clock, pending = dispatch
    original = module.ask.side_effect

    def infer(*args, **kwargs):
        clock.now += elapsed
        node._on_odom(odom(20.0))
        node._on_people(crowd(30.0))
        return original(*args, **kwargs)

    module.ask.side_effect = infer
    run_worker(node, pending)
    data = telemetry(node)
    assert data["dispatch_check_age_s"] == elapsed
    assert data["dispatch_status"] == status
    if status == "submitted":
        goal = node.nav.send_goal_async.call_args.args[0]
        assert goal.poses[0].pose.position.x == 23.0
    else:
        node.nav.send_goal_async.assert_not_called()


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
    assert data["dispatch_check_age_s"] == (0.0 if phase == 2 else None)
    assert data["valid"] and data["decision"] == "LEFT" and data["error"] is None
    assert not node.busy
    if outcome == "send_error":
        node.nav.send_goal_async.assert_called_once()
    else:
        node.nav.send_goal_async.assert_not_called()
    assert all(call[0] in ("wait_for_server", "send_goal_async") for call in node.nav.mock_calls)


def test_expiry_allows_later_fresh_attempt_without_immediate_retry(dispatch):
    module, node, clock, pending = dispatch
    node._tick()
    clock.now = 13.0
    work = pending.pop()
    work["target"](*work["args"])
    assert telemetry(node)["dispatch_status"] == "expired"
    assert not node.busy and not pending
    module.ask.assert_called_once()
    node._on_odom(odom())
    node._on_people(crowd())
    run_worker(node, pending)
    assert telemetry(node)["dispatch_status"] == "submitted"
    node.nav.send_goal_async.assert_called_once()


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
