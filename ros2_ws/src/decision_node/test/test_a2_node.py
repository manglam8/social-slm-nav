"""A2 orchestration with synthetic observations and a stub provenance verifier."""

from contextlib import nullcontext
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from conftest import robot_tf
from decision_node.a1_runtime import A1Runtime
from decision_node.a2_history import PedestrianHistory, VerifiedPublisherRun
from decision_node.a2_runtime import A2Runtime
from decision_node.ollama_client import A0_SCHEMA
from test_a1_node import a1_ros, run, startup
from test_a1_runtime import SECOND, odom, people


RUN = VerifiedPublisherRun("fixture-publisher", "run-1")
A = ("alice", 3, 0, 0.5, 0)
B = ("bob", 5, 0, 3, 0)
FASTER_A = ("alice", 3, 0, 1, 0)
NEAR_B = ("bob", 2, 0, 3, 0)
UNAVAILABLE = "Absolute pedestrian speed history: unavailable."


@pytest.fixture
def a2_node(dispatch, a1_ros, monkeypatch):
    module, node, clock, _ = dispatch
    node.prompt_stage = "A2"
    node.a1_horizon_s = 10.0
    clock.wall = 0
    node._a1 = A1Runtime(contract="verified_sim_time", wall_now=lambda: clock.wall,
                         capture_names=True)
    node._a2 = A2Runtime(PedestrianHistory(max_gap_ns=SECOND // 5, wall_now=node._a1.wall_now))
    node._a2_min_span = SECOND // 10
    node._a2_contract = "verified_names"
    node._a2_source = RUN.publisher
    node.get_clock.return_value.clock_type = "ROS_TIME"
    node.get_parameter = Mock(return_value=NS(value=True))
    # Only this test fixture supplies publisher/run attestations.
    monkeypatch.setattr(node, "_verified_a2_run", lambda info: info.verified_run)
    return dispatch


def publish(state, offset, rows, *, run_token=RUN, paired=True, frame="map"):
    _, node, clock, _ = state
    clock.now = 10 + offset
    stamp = int(clock.now * SECOND)
    msg = people(stamp, records=tuple(row[1:] for row in rows), frame=frame)
    for row, pedestrian in zip(rows, msg.people):
        if row[0] is not None:
            pedestrian.name = row[0]
    node._on_a2_people(msg, NS(verified_run=run_token))
    if paired:
        node._on_a1_odometry(odom(stamp))
    return stamp


def samples(state, name, stamp):
    _, node, _, _ = state
    with node._state_lock:
        return node._a2.history.snapshot(name, context=RUN, cutoff_ns=stamp, now_ns=stamp)


def seed(state):
    publish(state, 0, (A, B))
    return publish(state, 0.125, (B, FASTER_A))


def assert_no_dispatch(state):
    _, node, _, pending = state
    node.nav.send_goal_async.assert_not_called()
    node.pub.publish.assert_not_called()
    assert not node.busy and not pending and not node._goal_attempted


def test_a2_startup_parameters_and_production_verifier_are_fail_closed(startup):
    startup.overrides.update(prompt_stage="A2", a2_identity_contract="verified_names",
                             a2_identity_source="/people")
    node = startup.cls()
    assert startup.defaults["prompt_stage"] == "A0"
    params = {name: descriptor for name, descriptor in startup.descriptors.items()
              if name.startswith("a2_")}
    assert len(params) == 9 and all(descriptor.read_only for descriptor in params.values())
    assert not node.set_parameters_atomically([NS(name="a2_identity_source", value="other")]).successful
    assert node._a2.context is None
    assert node._verified_a2_run({"publisher_gid": bytes(16)}) is None
    assert startup.cls.create_subscription.call_args.args[2] == node._on_a2_people
    assert startup.cls.create_timer.call_count == 2


@pytest.mark.parametrize("overrides", [
    {"a2_identity_contract": "assumed"},
    {"a2_identity_contract": "verified_names", "a2_identity_source": ""},
    {"a2_max_observation_gap_s": 0},
    {"a2_history_window_s": 0.05},
    {"a2_max_total_samples": 0},
])
def test_a2_bad_parameters_fail_before_entities(startup, overrides):
    startup.overrides.update(prompt_stage="A2", **overrides)
    with pytest.raises(ValueError):
        startup.cls()
    startup.cls.destroy_node.assert_called_once()
    startup.cls.create_subscription.assert_not_called()


def test_reordered_people_keep_same_scene_mapping_and_navigation(a2_node):
    module, node, _, pending = a2_node
    stamp = seed(a2_node)
    assert [p.vx for p in samples(a2_node, "alice", stamp)] == [0.5, 1]
    assert [p.vx for p in samples(a2_node, "bob", stamp)] == [3, 3]
    run(node, pending)
    _, prompt, schema = module.ask.call_args.args
    assert "0.5 m/s initially, 1.0 m/s most recently" in prompt
    assert "alice" not in prompt and "bob" not in prompt
    assert "previous decision" not in prompt
    assert schema is A0_SCHEMA
    assert len(node.nav.send_goal_async.call_args.args[0].poses) == 2


@pytest.mark.parametrize("case", ["missing", "duplicate", "unverified", "wrong source", "default"])
def test_identity_unavailable_keeps_valid_a1_facts(a2_node, case):
    module, node, _, pending = a2_node
    seed(a2_node)
    rows = (FASTER_A, B)
    run_token = RUN
    if case == "missing":
        rows = ((None, *FASTER_A[1:]), B)
    elif case == "duplicate":
        rows = (FASTER_A, ("alice", *B[1:]))
    elif case == "unverified":
        run_token = None
    elif case == "wrong source":
        run_token = VerifiedPublisherRun("unexpected", RUN.run)
    else:
        node._a2_contract = "unverified"
    publish(a2_node, 0.25, rows, run_token=run_token)
    run(node, pending)
    prompt = module.ask.call_args.args[1]
    assert UNAVAILABLE in prompt and "Relative motion:" in prompt
    node.nav.send_goal_async.assert_called_once()


def test_same_stamp_name_correction_revokes_request_and_poisons_replay(a2_node):
    module, node, _, pending = a2_node
    stamp = seed(a2_node)
    epoch = node._a1.epoch
    node._tick()
    publish(a2_node, 0.125, (B, ("replacement", *FASTER_A[1:])))
    assert node._a1.epoch == epoch
    publish(a2_node, 0.125, (B, FASTER_A))
    assert samples(a2_node, "alice", stamp) == ()
    work = pending.pop()
    work["target"](*work["args"])
    module.ask.assert_not_called()
    assert_no_dispatch(a2_node)
    stamp = publish(a2_node, 0.25, (FASTER_A, B))
    assert [p.stamp_ns for p in samples(a2_node, "alice", stamp)] == [stamp]


@pytest.mark.parametrize("change", ["swap", "swap back", "pending", "clock", "invalid", "run",
                                    "expired", "scene expired", "shutdown"])
def test_changes_during_inference_revoke_history_backed_result(a2_node, change):
    module, node, clock, pending = a2_node
    seed(a2_node)
    reply = module.ask.side_effect

    def changed(*args, **kwargs):
        if change in ("swap", "swap back"):
            publish(a2_node, 0.1875, (FASTER_A, NEAR_B))
            if change == "swap back":
                publish(a2_node, 0.25, (B, FASTER_A))
        elif change == "pending":
            publish(a2_node, 0.1875, (FASTER_A, B), paired=False)
        elif change == "clock":
            node._on_a1_clock_jump(None)
        elif change == "invalid":
            publish(a2_node, 0.1875, (FASTER_A,), frame="odom")
        elif change == "run":
            publish(a2_node, 0.1875, (FASTER_A, B),
                    run_token=VerifiedPublisherRun(RUN.publisher, "run-2"))
        elif change == "expired":
            clock.wall = SECOND // 5 + 1
        elif change == "scene expired":
            clock.now += 0.625
        else:
            node._stopping.set()
        return reply(*args, **kwargs)

    module.ask.side_effect = changed
    run(node, pending)
    module.ask.assert_called_once()
    assert_no_dispatch(a2_node)


def test_same_verified_encounter_can_advance_while_busy(a2_node):
    module, node, _, pending = a2_node
    seed(a2_node)
    reply = module.ask.side_effect

    def same_target(*args, **kwargs):
        assert node.busy
        stamp = publish(a2_node, 0.1875, (FASTER_A, B))
        assert len(samples(a2_node, "alice", stamp)) == 3
        return reply(*args, **kwargs)

    module.ask.side_effect = same_target
    run(node, pending)
    node.nav.send_goal_async.assert_called_once()
    assert not node.busy


def test_history_expiration_after_action_server_wait(a2_node):
    _, node, clock, pending = a2_node
    seed(a2_node)

    def wait(**kwargs):
        clock.wall = SECOND // 5 + 1
        return True

    node.nav.wait_for_server.side_effect = wait
    run(node, pending)
    node.nav.wait_for_server.assert_called_once()
    assert_no_dispatch(a2_node)


def test_pending_tf_retries_and_replacement_breaks_continuity(a2_node):
    module, node, _, pending = a2_node
    publish(a2_node, 0, (A, B))
    node.tf_buffer.lookup_transform.side_effect = module.TransformException("not ready")
    stamp = publish(a2_node, 0.125, (FASTER_A, B))
    assert len(samples(a2_node, "alice", stamp)) == 1
    run(node, pending)
    module.ask.assert_not_called()
    stamp = publish(a2_node, 0.1875, (FASTER_A, B))
    node.tf_buffer.lookup_transform.side_effect = None
    node._sample_a2()
    assert [p.stamp_ns for p in samples(a2_node, "alice", stamp)] == [stamp]
    run(node, pending)
    assert UNAVAILABLE in module.ask.call_args.args[1]


def test_missing_odom_and_expired_pending_scene_cannot_seed_history(a2_node):
    module, node, clock, pending = a2_node
    stamp = publish(a2_node, 0, (A,), paired=False)
    assert samples(a2_node, "alice", stamp) == ()
    run(node, pending)
    module.ask.assert_not_called()
    clock.wall = SECOND
    node._on_a1_odometry(odom(stamp))
    assert samples(a2_node, "alice", stamp) == ()
    run(node, pending)
    assert_no_dispatch(a2_node)


def test_revision_replaced_during_unlocked_tf_cannot_commit(a2_node):
    _, node, _, _ = a2_node

    def lookup(*args):
        assert not node._state_lock.locked()
        node.tf_buffer.lookup_transform.side_effect = None
        publish(a2_node, 0.125, (B,))
        return robot_tf()

    node.tf_buffer.lookup_transform.side_effect = lookup
    publish(a2_node, 0, (A,))
    stamp = 10 * SECOND + SECOND // 8
    assert samples(a2_node, "alice", stamp) == ()
    assert [p.stamp_ns for p in samples(a2_node, "bob", stamp)] == [stamp]


def test_unverified_a1_contract_blocks_a2_and_endpoint(a2_node):
    module, node, _, pending = a2_node
    node._a1.contract = "unverified"
    stamp = publish(a2_node, 0, ())
    assert samples(a2_node, "alice", stamp) == ()
    run(node, pending)
    module.ask.assert_not_called()
    assert_no_dispatch(a2_node)


def test_valid_empty_scene_expires_history_and_keeps_endpoint_fallback(a2_node):
    module, node, _, pending = a2_node
    seed(a2_node)
    stamp = publish(a2_node, 0.1875, ())
    assert samples(a2_node, "alice", stamp) == ()
    run(node, pending)
    module.ask.assert_not_called()
    assert len(node.nav.send_goal_async.call_args.args[0].poses) == 1


def test_shutdown_disables_history_and_ignores_late_callbacks(a2_node):
    _, node, _, _ = a2_node
    seed(a2_node)
    assert node.prepare_shutdown()
    publish(a2_node, 0.25, (A,))
    assert node._a2.context is None
    assert not node.busy


def test_kinematic_conflict_stays_poisoned_across_invalid_input(a2_node):
    _, node, _, _ = a2_node
    stamp = seed(a2_node)
    publish(a2_node, 0.125, (A, B))
    publish(a2_node, 0.125, (B, FASTER_A), frame="odom")
    publish(a2_node, 0.125, (B, FASTER_A))
    assert samples(a2_node, "alice", stamp) == ()
    node._on_a1_clock_jump(None)
    stamp = publish(a2_node, 0, (FASTER_A, B))
    assert [p.stamp_ns for p in samples(a2_node, "alice", stamp)] == [stamp]


def test_same_name_reappearance_after_expiry_has_no_old_history(a2_node):
    module, node, clock, pending = a2_node
    seed(a2_node)
    node._tick()
    clock.wall = SECOND // 5 + 1
    stamp = publish(a2_node, 0.1875, (FASTER_A, B))
    assert [p.stamp_ns for p in samples(a2_node, "alice", stamp)] == [stamp]
    work = pending.pop()
    work["target"](*work["args"])
    module.ask.assert_not_called()
    assert_no_dispatch(a2_node)
    run(node, pending)
    assert UNAVAILABLE in module.ask.call_args.args[1]


def test_target_change_at_locked_dispatch_guard(a2_node, monkeypatch):
    _, node, _, pending = a2_node
    seed(a2_node)
    check = node._check_a1_scene

    def checked(scene, request=None):
        check(scene, request)
        if request is not None and node.nav.wait_for_server.called:
            publish(a2_node, 0.1875, (FASTER_A, NEAR_B))

    monkeypatch.setattr(node, "_check_a1_scene", checked)
    run(node, pending)
    node.nav.wait_for_server.assert_called_once()
    assert_no_dispatch(a2_node)


def test_humble_executor_delivers_registered_people_callback_with_one_argument(startup, monkeypatch):
    startup.overrides.update(prompt_stage="A2", a1_input_contract="verified_sim_time",
                             a2_identity_contract="verified_names", a2_identity_source="/people")
    node = startup.cls()
    stamp = 10 * SECOND
    verifier = Mock(wraps=node._verified_a2_run)
    monkeypatch.setattr(node, "_verified_a2_run", verifier)
    startup.clock.now.return_value = NS(nanoseconds=stamp, to_msg=lambda: "stamp")
    node.tf_buffer.lookup_transform.return_value = robot_tf()
    pending = []
    monkeypatch.setattr(startup.module, "threading", NS(Thread=lambda **kwargs:
                        NS(start=lambda: pending.append(kwargs))))
    monkeypatch.setattr(startup.module, "ask", Mock(return_value=NS(
        parsed={}, valid=False, raw="", wall_s=0, total_duration_s=None,
        error=None, metadata_error=None)))
    monkeypatch.setattr(startup.module, "PausedWorld", lambda *args, **kwargs: nullcontext(NS(ok=True)))

    people_callback = startup.cls.create_subscription.call_args_list[-1].args[2]
    message = people()
    message.people[0].name = "unverified-name"
    people_callback(message)
    node._on_a1_odometry(odom())
    run(node, pending)

    verifier.assert_not_called()
    assert node._a2.context is None
    _, prompt, schema = startup.module.ask.call_args.args
    assert UNAVAILABLE in prompt and "Relative motion:" in prompt
    assert "unverified-name" not in prompt
    assert schema is A0_SCHEMA


def test_pending_same_stamp_tie_reorder_cannot_restore_old_encounter(a2_node):
    module, node, _, pending = a2_node
    publish(a2_node, 0, (A, ("bob", *A[1:])))
    tied_a, tied_b = FASTER_A, ("bob", *FASTER_A[1:])
    publish(a2_node, 0.125, (tied_a, tied_b))
    node._tick()
    work = pending.pop()
    assert "speed increased" in work["args"][0]

    revision = node._a1.people_identity
    publish(a2_node, 0.125, (tied_a, tied_b))
    assert node._a1.people_identity is revision

    node.tf_buffer.lookup_transform.side_effect = module.TransformException("TF pending")
    publish(a2_node, 0.125, (tied_b, tied_a))
    assert node._a2.pending(node._a1.people_identity)
    node.tf_buffer.lookup_transform.side_effect = None
    publish(a2_node, 0.125, (tied_a, tied_b))
    work["target"](*work["args"])

    module.ask.assert_not_called()
    assert_no_dispatch(a2_node)


def test_unknown_source_cannot_clear_same_run_conflict(a2_node):
    _, node, _, _ = a2_node
    stamp = seed(a2_node)
    corrected = (B, ("other", *FASTER_A[1:]))
    publish(a2_node, 0.125, corrected)
    assert samples(a2_node, "alice", stamp) == ()
    publish(a2_node, 0.125, (B, FASTER_A), run_token=None)
    assert node._a2.context is None

    publish(a2_node, 0.125, (B, FASTER_A))
    assert samples(a2_node, "alice", stamp) == ()
    publish(a2_node, 0.125, corrected)
    assert samples(a2_node, "other", stamp) == ()
    fresh = publish(a2_node, 0.1875, (FASTER_A, B))
    assert [p.stamp_ns for p in samples(a2_node, "alice", fresh)] == [fresh]


def test_endpoint_fallback_rejects_superseded_no_target_revision(a2_node, monkeypatch):
    module, node, _, pending = a2_node
    publish(a2_node, 0, ())
    select = node._a1_selection

    def select_then_publish():
        selection = select()
        if node.nav.wait_for_server.called:
            assert selection[2] is None
            publish(a2_node, 0.125, (A,))
        return selection

    monkeypatch.setattr(node, "_a1_selection", select_then_publish)
    run(node, pending)

    module.ask.assert_not_called()
    assert_no_dispatch(a2_node)


def test_humble_parameter_type_error_destroys_partial_a2_node(startup, monkeypatch):
    from conftest import HumbleInvalidParameterTypeException

    startup.overrides.update(prompt_stage="A2", a2_max_people=True)
    declare = startup.cls.declare_parameter

    def typed_declare(self, name, value=None, descriptor=None):
        override = startup.overrides.get(name, value)
        if name == "a2_max_people" and type(override) is not type(value):
            raise HumbleInvalidParameterTypeException(NS(name=name, value=override), "INTEGER")
        return declare(self, name, value, descriptor)

    monkeypatch.setattr(startup.cls, "declare_parameter", typed_declare)
    with pytest.raises(HumbleInvalidParameterTypeException, match="a2_max_people"):
        startup.cls()

    startup.cls.destroy_node.assert_called_once()
    startup.cls.create_subscription.assert_not_called()
