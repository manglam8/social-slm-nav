"""A1 opt-in orchestration using controlled workers, ROS stubs and synthetic time."""
import json
import math
import sys
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from conftest import robot_tf
from decision_node.a1_runtime import A1Runtime, A1Unavailable
from decision_node.ollama_client import A0_SCHEMA
from test_a1_runtime import SECOND, people, odom


class HumbleJumpThreshold:
    """Signature-faithful Humble stub: both keyword-only bounds are required."""

    def __init__(self, *, min_forward, min_backward, on_clock_change=True):
        self.min_forward = min_forward
        self.min_backward = min_backward
        self.on_clock_change = on_clock_change


@pytest.fixture
def a1_ros(node_module, monkeypatch):
    for name, exports in {
        "nav_msgs": {}, "nav_msgs.msg": {"Odometry": type("Odometry", (), {})},
        "rclpy.clock": {"JumpThreshold": HumbleJumpThreshold}, "rclpy.duration": {"Duration": NS},
    }.items():
        mod = ModuleType(name)
        mod.__dict__.update(exports)
        monkeypatch.setitem(sys.modules, name, mod)
    node_module.rclpy.time.Time.side_effect = lambda **kw: NS(**kw) if kw else "latest"
    return node_module


@pytest.fixture
def startup(a1_ros, monkeypatch):
    cls = a1_ros.A0Node
    overrides = {"goal_x": 10., "goal_y": 0., "prompt_stage": "A1", "phase": 2,
                 "a1_odom_topic": "/measured_odom"}
    defaults, descriptors, parameters = {}, {}, {}

    def declare(self, name, value=None, descriptor=None):
        defaults[name] = value
        descriptors[name] = descriptor
        parameters[name] = NS(name=name, value=overrides.get(name, value))
        return parameters[name]

    def set_parameters_atomically(self, updates):
        # Isolated ROS descriptor enforcement, not a real parameter service.
        for update in updates:
            if getattr(descriptors.get(update.name), "read_only", False):
                return NS(successful=False, reason=f"{update.name} is read-only")
        for update in updates:
            parameters[update.name] = update
        return NS(successful=True, reason="")

    monkeypatch.setattr(cls, "set_parameters_atomically", set_parameters_atomically, raising=False)

    monkeypatch.setattr(cls, "declare_parameter", declare, raising=False)
    sim = NS(value=True)
    monkeypatch.setattr(cls, "get_parameter", lambda self, name: sim, raising=False)
    clock = Mock(clock_type="ROS_TIME")
    monkeypatch.setattr(cls, "get_clock", lambda self: clock, raising=False)
    for name in ("create_subscription", "create_publisher", "create_timer", "destroy_node"):
        monkeypatch.setattr(cls, name, Mock(), raising=False)
    return NS(cls=cls, overrides=overrides, defaults=defaults, clock=clock, sim=sim,
              descriptors=descriptors, parameters=parameters, module=a1_ros)


def test_a1_only_subscriptions_and_default_unverified_gate(startup):
    node = startup.cls()
    calls = startup.cls.create_subscription.call_args_list
    assert [(c.args[0].__name__, c.args[1]) for c in calls[:1]] == [("Odometry", "/measured_odom")]
    assert calls[1].args[1] == "/people"
    assert startup.defaults["prompt_stage"] == "A0"
    assert node._a1.contract == "unverified"
    startup.clock.create_jump_callback.assert_called_once()
    with pytest.raises(A1Unavailable, match="unverified"):
        node._a1.scene(10 * SECOND)


def test_a0_creates_no_odometry_or_clock_jump_entities(startup):
    startup.overrides["prompt_stage"] = "A0"
    node = startup.cls()
    assert node.prompt_stage == "A0" and not hasattr(node, "_a1")
    startup.cls.create_subscription.assert_called_once()
    assert startup.cls.create_subscription.call_args.args[1] == "/people"
    startup.clock.create_jump_callback.assert_not_called()
    assert not any(name.startswith("a1_") for name in startup.defaults)


@pytest.mark.parametrize("name,value", [("prompt_stage", "a1"), ("prompt_stage", "A3"),
    ("prompt_stage", True), ("a1_input_contract", "wall"), ("a1_odom_topic", ""),
    ("a1_max_observation_age_s", -1), ("a1_max_observation_age_s", math.nan),
    ("a1_history_size", 0), ("a1_prediction_horizon_s", math.inf),
    ("a1_prediction_horizon_s", -1), ("a1_prediction_horizon_s", True),
    ("radius_m", math.nan), ("radius_m", -1), ("phase", 1)])
def test_bad_config_fails_before_entities(startup, name, value):
    startup.overrides[name] = value
    with pytest.raises(ValueError):
        startup.cls()
    startup.cls.destroy_node.assert_called_once()
    startup.cls.create_subscription.assert_not_called()
    startup.cls.create_timer.assert_not_called()


def test_a1_rejects_system_time_node(startup):
    startup.sim.value = False
    with pytest.raises(ValueError, match="use_sim_time"):
        startup.cls()
    startup.cls.create_subscription.assert_not_called()


@pytest.fixture
def a1_node(dispatch, a1_ros):
    module, node, clock, pending = dispatch
    node.prompt_stage = "A1"
    node.a1_horizon_s = 10.
    clock.wall = 0
    node._a1 = A1Runtime(contract="verified_sim_time", wall_now=lambda: clock.wall)
    node.get_clock.return_value.clock_type = "ROS_TIME"
    node.get_parameter = Mock(return_value=NS(value=True))
    node._on_people(people())
    node._on_a1_odometry(odom())
    node.tf_buffer.reset_mock()
    return dispatch


def run(node, pending):
    node._tick()
    if pending:
        work = pending.pop()
        work["target"](*work["args"])


def assert_skipped(state):
    module, node, clock, pending = state
    assert not node.busy and not pending
    node.nav.send_goal_async.assert_not_called()
    module.ask.assert_not_called()


def test_a1_prompt_schema_and_navigation(a1_node):
    module, node, clock, pending = a1_node
    run(node, pending)
    args = module.ask.call_args.args
    assert args[2] is A0_SCHEMA
    assert "approaching the robot" in args[1]
    assert "radial velocity -2.0 m/s" in args[1]
    assert "0.0 m in 1.5 s" in args[1]
    assert "Group flow: unavailable" in args[1]
    assert args[1].endswith("Answer LEFT, RIGHT or STRAIGHT.")
    observation, dispatch = node.tf_buffer.lookup_transform.call_args_list
    assert observation.args[:2] == ("map", "base_link")
    assert observation.args[2].nanoseconds == 10 * SECOND
    assert dispatch.args == ("map", "base_link", "latest")
    goal = node.nav.send_goal_async.call_args.args[0]
    assert len(goal.poses) == 2
    assert goal.poses[0].pose.position.x == 3
    assert goal.poses[0].pose.position.y == .8
    assert goal.poses[-1].pose.orientation.w == 1
    assert not node.busy
    assert json.loads(node.pub.publish.call_args.args[0].data)["dispatch_status"] == "submitted"


def test_rotation_selection_preserves_original_map_record(a1_node):
    module, node, clock, pending = a1_node
    node.tf_buffer.lookup_transform.return_value = robot_tf(100, 50, math.pi / 2)
    # Behind, nearest ahead (index 1), then farther ahead. Map vx=-1 closes sideways.
    node._on_people(people(records=((100, 49, 0, 0), (99, 54, 0, -1), (100, 58, 0, -1))))
    node._tick()
    prompt = pending[0]["args"][0]
    assert "4.1 m from" in prompt
    assert "to the robot's left" in prompt
    assert "1.0 m in 2.0 s" in prompt
    assert len(pending) == 1


def test_equal_distance_selection_and_output_are_deterministic(a1_node):
    module, node, clock, pending = a1_node
    node._on_people(people(records=((3, 1, -1, 0), (3, -1, 1, 0))))
    node._tick()
    first = pending.pop()["args"][0]
    assert "to the robot's left" in first
    node.busy = False
    node._tick()
    assert pending.pop()["args"][0] == first


@pytest.mark.parametrize("invalid", ["unverified", "missing_velocity", "bad_people_frame",
    "bad_odom_frame", "nan_velocity", "missing_stamp", "zero_stamp", "unsynchronized", "stale",
    "future", "missing_tf", "bad_tf", "tilted_tf", "bad_feature"])
def test_inputs_fail_closed_and_release_busy(a1_node, invalid, monkeypatch):
    module, node, clock, pending = a1_node
    if invalid == "unverified":
        node._a1.contract = "unverified"
    elif invalid == "missing_velocity":
        node._a1.odometry.clear()
    elif invalid == "bad_people_frame":
        node._on_people(people(frame="odom"))
    elif invalid == "bad_odom_frame":
        node._on_a1_odometry(odom(child="base_footprint"))
    elif invalid == "nan_velocity":
        node._on_a1_odometry(odom(vx=math.nan))
    elif invalid == "missing_stamp":
        msg = people()
        del msg.header.stamp
        node._on_people(msg)
    elif invalid == "zero_stamp":
        node._on_people(people(0))
    elif invalid == "unsynchronized":
        node._on_a1_odometry(odom(10 * SECOND - 1))  # invalidates older history
    elif invalid == "stale":
        clock.now += .500000001
    elif invalid == "future":
        node._on_people(people(11 * SECOND))
    elif invalid == "missing_tf":
        node.tf_buffer.lookup_transform.side_effect = module.TransformException("no historical TF")
    elif invalid == "bad_tf":
        node.tf_buffer.lookup_transform.return_value = robot_tf()
        node.tf_buffer.lookup_transform.return_value.transform.rotation.w = 0
    elif invalid == "tilted_tf":
        node.tf_buffer.lookup_transform.return_value.transform.rotation.x = .1
    else:
        monkeypatch.setattr(module, "assemble_a1_features", Mock(side_effect=ValueError("invalid features")))
    run(node, pending)
    assert_skipped(a1_node)
    assert not node._goal_attempted


@pytest.mark.parametrize("where", ["queued", "inference", "server_wait", "wall_wait"])
def test_expiry_prevents_dispatch_and_releases_busy(a1_node, where):
    module, node, clock, pending = a1_node
    infer = module.ask.side_effect

    def expire():
        clock.now += 1

    if where == "queued":
        node._tick()
        expire()
        work = pending.pop()
        work["target"](*work["args"])
        module.ask.assert_not_called()
    else:
        if where == "inference":
            def slow_infer(*args, **kwargs):
                expire()
                return infer(*args, **kwargs)
            module.ask.side_effect = slow_infer
        elif where in ("server_wait", "wall_wait"):
            def wait(**kwargs):
                if where == "wall_wait":
                    clock.wall += SECOND
                else:
                    expire()
                return True
            node.nav.wait_for_server.side_effect = wait
        run(node, pending)
        module.ask.assert_called_once()
    node.nav.send_goal_async.assert_not_called()
    assert not node.busy and not node._goal_attempted


def test_clock_reset_during_inference_discards_result(a1_node):
    module, node, clock, pending = a1_node
    infer = module.ask.side_effect
    def reset(*args, **kwargs):
        node._on_a1_clock_jump(NS())
        # Clock may catch up before the pending response returns.
        node._on_people(people())
        node._on_a1_odometry(odom())
        return infer(*args, **kwargs)
    module.ask.side_effect = reset
    run(node, pending)
    node.nav.send_goal_async.assert_not_called()
    assert not node.busy


@pytest.mark.parametrize("change", ["none", "target", "invalid", "expired"])
def test_endpoint_fallback_rechecks_a1_scene(a1_node, change):
    module, node, clock, pending = a1_node
    node._on_people(people(records=()))
    def wait(**kwargs):
        if change == "target":
            node._on_people(people())
        elif change == "invalid":
            node._on_people(people(frame="odom"))
        elif change == "expired":
            clock.now += 1
        return True
    node.nav.wait_for_server.side_effect = wait
    run(node, pending)
    module.ask.assert_not_called()
    assert not node.busy
    if change == "none":
        node.nav.send_goal_async.assert_called_once()
        assert len(node.nav.send_goal_async.call_args.args[0].poses) == 1
        run(node, pending)
        node.nav.send_goal_async.assert_called_once()
    else:
        node.nav.send_goal_async.assert_not_called()
        assert not node._goal_attempted


@pytest.mark.parametrize("failure", ["prompt", "ask", "thread_start", "wait", "send", "publish"])
def test_exceptions_release_busy(a1_node, failure, monkeypatch):
    module, node, clock, pending = a1_node
    if failure == "prompt":
        monkeypatch.setattr(module, "a1_prompt", Mock(side_effect=RuntimeError("controlled")))
    elif failure == "ask":
        module.ask.side_effect = RuntimeError("controlled")
    elif failure == "thread_start":
        monkeypatch.setattr(module.threading, "Thread", lambda **kw: NS(start=Mock(side_effect=RuntimeError("controlled"))))
    elif failure == "wait":
        node.nav.wait_for_server.side_effect = RuntimeError("controlled")
    elif failure == "send":
        node.nav.send_goal_async.side_effect = RuntimeError("controlled")
    else:
        node.pub.publish.side_effect = RuntimeError("controlled")
    if failure in ("wait", "send"):
        run(node, pending)
    else:
        with pytest.raises(RuntimeError, match="controlled"):
            run(node, pending)
    assert not node.busy


def test_shutdown_before_worker_start_never_calls_model(a1_node):
    module, node, clock, pending = a1_node
    node._tick()
    node._stopping.set()
    work = pending.pop()
    work["target"](*work["args"])
    assert_skipped(a1_node)


def test_ties_ahead_filter_and_snapshot_consistency(a1_node):
    module, node, clock, pending = a1_node
    node._on_people(people(records=((-1, 0, 0, 0), (3, 1, -2, 0), (3, -1, 2, 0))))
    original = node._robot_frame
    def update(pose, records):
        assert node.busy and not node._state_lock.locked()
        clock.now += .01
        node._on_people(people(10 * SECOND + 10_000_000, records=((9, -1, 9, 0),)))
        node._tick()
        return original(pose, records)
    node._robot_frame = update
    node._tick()
    assert len(pending) == 1
    prompt = pending[0]["args"][0]
    assert "to the robot's left" in prompt
    assert "approaching the robot" in prompt
    assert "1.0 m in 1.0 s" in prompt
    work = pending.pop()
    work["target"](*work["args"])
    assert not node.busy


def test_expiry_during_fallback_recheck_never_consumes_goal_attempt(a1_node):
    module, node, clock, pending = a1_node
    node._on_people(people(records=()))
    original = node._robot_frame
    waited = NS(done=False)
    def wait(**kwargs):
        waited.done = True
        return True
    def selection(pose, records):
        result = original(pose, records)
        if waited.done:
            clock.now += 1
        return result
    node.nav.wait_for_server.side_effect = wait
    node._robot_frame = selection
    run(node, pending)
    node.nav.send_goal_async.assert_not_called()
    assert not node._goal_attempted and not node.busy


def test_missing_robot_velocity_is_not_zero_or_endpoint_fallback(a1_node):
    module, node, clock, pending = a1_node
    node._a1.odometry.clear()
    run(node, pending)
    assert_skipped(a1_node)
    node.tf_buffer.lookup_transform.assert_not_called()


def test_observation_tf_failure_never_tries_latest(a1_node):
    module, node, clock, pending = a1_node
    node.tf_buffer.lookup_transform.side_effect = module.TransformException("missing timestamp")
    run(node, pending)
    assert_skipped(a1_node)
    node.tf_buffer.lookup_transform.assert_called_once()
    assert node.tf_buffer.lookup_transform.call_args.args[2].nanoseconds == 10 * SECOND


def test_invalid_reply_keeps_existing_no_navigation_contract(a1_node):
    module, node, clock, pending = a1_node
    module.ask.side_effect = None
    module.ask.return_value = NS(parsed=None, valid=False, raw="bad", wall_s=.1,
                                total_duration_s=None, error="invalid", metadata_error=None)
    run(node, pending)
    node.nav.wait_for_server.assert_not_called()
    node.nav.send_goal_async.assert_not_called()
    assert json.loads(node.pub.publish.call_args.args[0].data)["dispatch_status"] == "invalid_reply"
    assert not node.busy


def test_switching_off_sim_time_revokes_a1_inputs(a1_node):
    module, node, clock, pending = a1_node
    node._tick()
    node.get_parameter.return_value.value = False
    work = pending.pop()
    work["target"](*work["args"])
    assert_skipped(a1_node)
    assert node._a1.people is None and not node._a1.odometry


def test_jump_callback_registration_and_reset(startup):
    node = startup.cls()
    callback = startup.clock.create_jump_callback.call_args.kwargs["post_callback"]
    threshold = startup.clock.create_jump_callback.call_args.args[0]
    assert threshold.min_forward is None
    assert threshold.min_backward.nanoseconds == -1
    assert threshold.on_clock_change is True
    epoch = node._a1.epoch
    callback(NS())
    assert node._a1.epoch == epoch + 1
    assert not node._a1.odometry and node._a1.people is None


def test_default_stage_is_a0_without_override(startup):
    del startup.overrides["prompt_stage"]
    node = startup.cls()
    assert node.prompt_stage == "A0"
    startup.cls.create_subscription.assert_called_once()
    assert not hasattr(node, "_a1")


def test_unrepresentable_relative_position_cannot_enable_fallback(a1_node):
    module, node, clock, pending = a1_node
    node._on_people(people(records=((1e308, 0, -1, 0),)))
    node.tf_buffer.lookup_transform.return_value = robot_tf(-1e308, 0)
    run(node, pending)
    assert_skipped(a1_node)
    assert not node._goal_attempted


def test_humble_jump_threshold_requires_both_keyword_only_bounds():
    with pytest.raises(TypeError, match="min_forward"):
        HumbleJumpThreshold(min_backward=NS(nanoseconds=-1))
    with pytest.raises(TypeError, match="min_backward"):
        HumbleJumpThreshold(min_forward=None)
    with pytest.raises(TypeError):
        HumbleJumpThreshold(None, NS(nanoseconds=-1))


@pytest.mark.parametrize("name,new_value", [
    ("prompt_stage", "A0"), ("a1_input_contract", "unverified"),
    ("a1_max_observation_age_s", .1), ("a1_history_size", 20),
    ("a1_odom_topic", "/other_odom"), ("a1_prediction_horizon_s", 3.),
])
def test_startup_only_parameter_updates_are_rejected(startup, name, new_value):
    # Verify actual declarations and exercise a descriptor-enforcing service stub.
    startup.overrides["a1_input_contract"] = "verified_sim_time"
    node = startup.cls()
    before = startup.parameters[name].value
    assert startup.descriptors[name].read_only is True
    result = node.set_parameters_atomically([NS(name=name, value=new_value)])
    assert not result.successful and name in result.reason
    assert startup.parameters[name].value == before
    assert node._a1.contract == "verified_sim_time"
    assert node.prompt_stage == "A1"


def test_a0_parameter_descriptors_are_preserved(startup):
    startup.overrides["prompt_stage"] = "A0"
    startup.cls()
    assert startup.descriptors["prompt_stage"].read_only is True
    assert startup.descriptors["goal_x"].dynamic_typing is True
    assert startup.descriptors["goal_y"].dynamic_typing is True
    for name in ("model", "interval_s", "radius_m", "phase", "people_topic"):
        assert startup.descriptors[name] is None


@pytest.mark.parametrize("failure", ["buffer", "listener", "jump", "odom_subscription",
                                      "publisher", "action_client", "timer"])
def test_partial_a1_constructor_failure_cleans_entities(startup, failure):
    module, cls = startup.module, startup.cls
    error = RuntimeError("startup failure")
    if failure == "buffer":
        module.Buffer.side_effect = error
    elif failure == "listener":
        module.TransformListener.side_effect = error
    elif failure == "jump":
        startup.clock.create_jump_callback.side_effect = error
    elif failure == "odom_subscription":
        cls.create_subscription.side_effect = error
    elif failure == "publisher":
        cls.create_publisher.side_effect = error
    elif failure == "action_client":
        module.ActionClient.side_effect = error
    else:
        cls.create_timer.side_effect = error
    with pytest.raises(RuntimeError, match="startup failure"):
        cls()
    cls.destroy_node.assert_called_once_with()
    if failure != "buffer":
        module.Buffer.return_value.jump_handle.unregister.assert_called_once_with()
    if failure not in ("buffer", "listener"):
        module.TransformListener.return_value.unregister.assert_called_once_with()
    if failure not in ("buffer", "listener", "jump"):
        startup.clock.create_jump_callback.return_value.unregister.assert_called_once_with()
    if failure == "timer":
        module.ActionClient.return_value.destroy.assert_called_once_with()


def test_a1_constructor_cleanup_runs_even_if_listener_cleanup_fails(startup):
    startup.cls.create_timer.side_effect = RuntimeError("timer failure")
    startup.module.TransformListener.return_value.unregister.side_effect = RuntimeError("cleanup failure")
    with pytest.raises(RuntimeError, match="cleanup failure"):
        startup.cls()
    startup.module.ActionClient.return_value.destroy.assert_called_once_with()
    startup.clock.create_jump_callback.return_value.unregister.assert_called_once_with()
    startup.module.Buffer.return_value.jump_handle.unregister.assert_called_once_with()
    startup.cls.destroy_node.assert_called_once_with()


def test_successful_a1_startup_keeps_ros_resources_registered(startup):
    node = startup.cls()
    startup.cls.destroy_node.assert_not_called()
    startup.module.Buffer.return_value.jump_handle.unregister.assert_not_called()
    startup.module.TransformListener.return_value.unregister.assert_not_called()
    startup.clock.create_jump_callback.return_value.unregister.assert_not_called()
    startup.module.ActionClient.return_value.destroy.assert_not_called()
    assert node._a1_jump_handle is startup.clock.create_jump_callback.return_value
    assert not node._stopping.is_set()


def test_a1_constructor_failure_also_cleans_main_context(startup, request):
    lifecycle = request.getfixturevalue("lifecycle")
    lifecycle.constructor.side_effect = startup.cls
    startup.cls.create_timer.side_effect = RuntimeError("startup timer failure")
    with pytest.raises(RuntimeError, match="startup timer failure"):
        startup.module.main()
    startup.cls.destroy_node.assert_called_once_with()
    lifecycle.module.rclpy.spin.assert_not_called()
    lifecycle.cleanup.assert_called_once_with()
    lifecycle.uninstall.assert_called_once_with()
