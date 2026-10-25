"""Passive Nav2 observation with manually completed Futures and isolated ROS stubs."""
import json
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from decision_node.ollama_client import Reply
from test_freshness import node_module
from test_sensor_freshness import crowd, gate, odom
from test_decision_expiry import dispatch


class ManualFuture:
    def __init__(self, node):
        self.node = node
        self.ready = False
        self.value = None
        self.error = None
        self.result_calls = 0
        self.on_done = None

    def done(self):
        assert not self.node._state_lock.locked()
        if self.on_done:
            self.on_done()
        return self.ready

    def result(self):
        assert not self.node._state_lock.locked()
        assert self.ready, "Pending Future must never be read"
        self.result_calls += 1
        if self.error:
            raise self.error
        return self.value

    def complete(self, value=None, error=None):
        self.ready, self.value, self.error = True, value, error

    def add_done_callback(self, callback):
        raise AssertionError("Application observer must not register callbacks")


@pytest.fixture
def observer(dispatch):
    module, node, clock, pending = dispatch
    events = []
    logger = Mock()

    def log(message):
        assert not node._state_lock.locked()
        assert not node._stopping.is_set()
        events.append(json.loads(message))

    logger.info.side_effect = log
    node.get_logger = Mock(return_value=logger)
    node.busy = True  # Polling must work even during another inference.

    def submit(future, decision="LEFT"):
        node.nav.send_goal_async.side_effect = None
        node.nav.send_goal_async.return_value = future
        status, age = node._send(decision, clock.now)
        assert status == "submitted" and age == 0.0
        return node._next_submission_id

    def handle(accepted=True, uuid_byte=1):
        result = ManualFuture(node)

        def get_result():
            assert not node._state_lock.locked()
            return result

        value = NS(accepted=accepted, goal_id=NS(uuid=bytes([uuid_byte] * 16)),
                   status=module.GoalStatus.STATUS_ACCEPTED,
                   get_result_async=Mock(side_effect=get_result))
        return value, result

    return NS(module=module, node=node, clock=clock, events=events,
              logger=logger, log=log, submit=submit, handle=handle)


def event_names(state, sid=None):
    return [event["event"] for event in state.events
            if sid is None or event["submission_id"] == sid]


def test_pending_submission_is_retained_and_logged_once(observer):
    state = observer
    future = ManualFuture(state.node)
    sid = state.submit(future)
    assert state.node._nav_goals[sid]["future"] is future and state.events == []
    for _ in range(3):
        state.node._tick()
    assert future.result_calls == 0
    assert event_names(state) == ["submission_requested"]
    assert state.events[0] == {
        "event": "submission_requested", "submission_id": sid, "goal_uuid": None,
        "raw_status": None, "event_time_s": 10.0, "decision": "LEFT",
        "waypoint": {"x": 3.0, "y": 0.8, "yaw": 0.0},
    }
    state.node.nav.send_goal_async.assert_called_once()


def test_immediate_acceptance_requests_result_once(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    sid = state.submit(future)
    for _ in range(3):
        state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted"]
    assert state.events[-1]["goal_uuid"] == "01" * 16
    handle.get_result_async.assert_called_once_with()
    assert result.result_calls == 0 and future.result_calls == 1
    assert sid in state.node._nav_goals


def test_rejected_goal_is_recorded_before_removal(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle(accepted=False)
    sid = state.submit(future)
    future.complete(handle)

    def log_before_removal(message):
        assert sid in state.node._nav_goals
        state.log(message)

    state.logger.info.side_effect = log_before_removal
    state.node._tick()
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_rejected"]
    handle.get_result_async.assert_not_called()
    assert state.node._nav_goals == {}


@pytest.mark.parametrize("status, event", [
    (4, "goal_succeeded"), (6, "goal_aborted"), (5, "goal_canceled"),
])
def test_terminal_outcomes_come_from_result_wrapper(observer, status, event):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    handle.status = 2  # Result wrapper, rather than this cached value, decides outcome.
    result.complete(NS(status=status, result=NS()))  # No invented result.success field.
    future.complete(handle)
    state.submit(future)
    state.node._tick()
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted", event]
    assert state.events[-1]["raw_status"] == status
    assert state.node._nav_goals == {}
    handle.get_result_async.assert_called_once()
    state.node.nav.send_goal_async.assert_called_once()
    state.node.nav.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize("status", [0, 1, 2, 3, 99, -1])
def test_unknown_or_nonterminal_result_status_is_not_success_or_failure(observer, status):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    result.complete(NS(status=status))
    state.submit(future)
    state.node._tick()
    assert event_names(state)[-1] == "result_unavailable"
    assert state.events[-1]["raw_status"] == status
    assert state.events[-1]["error_stage"] == "result_status"
    assert state.events[-1]["error"] == "Terminal outcome unknown"
    assert state.node._nav_goals == {}


def test_executing_is_observed_once_not_inferred_from_acceptance(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    state.submit(future)
    state.node._tick()
    assert "goal_executing" not in event_names(state)
    handle.status = 2
    state.node._tick()
    state.node._tick()
    assert event_names(state).count("goal_executing") == 1
    assert state.events[-1]["raw_status"] == 2
    result.complete(NS(status=4))
    state.node._tick()
    assert event_names(state)[-1] == "goal_succeeded"
    handle.get_result_async.assert_called_once()


@pytest.mark.parametrize("stage", ["goal_response", "result_response"])
@pytest.mark.parametrize("exception", [RuntimeError("ROS error"), ValueError("stored error"),
                                       TypeError("stored type error")])
def test_stored_future_exceptions_are_reported_at_external_boundary(observer, stage, exception):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    if stage == "goal_response":
        future.complete(error=exception)
    else:
        future.complete(handle)
        result.complete(error=exception)
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["event"] == "result_unavailable"
    assert state.events[-1]["error_stage"] == stage
    assert type(exception).__name__ in state.events[-1]["error"]
    assert state.node._nav_goals == {}


@pytest.mark.parametrize("value", [None, True, NS(), NS(accepted=None), NS(accepted=1),
                                   NS(accepted=True, goal_id=NS(uuid=[1]))])
def test_malformed_goal_responses_do_not_crash_timer(observer, value):
    state = observer
    future = ManualFuture(state.node)
    future.complete(value)
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["error_stage"] == "goal_response"
    assert state.node._nav_goals == {}


@pytest.mark.parametrize("value", [None, NS(), NS(status=None), NS(status=True), NS(status="4")])
def test_malformed_result_wrappers_do_not_crash_timer(observer, value):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    result.complete(value)
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["error_stage"] == "result_response"
    assert state.node._nav_goals == {}


@pytest.mark.parametrize("stage", ["submission", "result"])
@pytest.mark.parametrize("bad_future", [None, True, NS(), NS(done=lambda: True)])
def test_invalid_future_interfaces_are_reported(observer, stage, bad_future):
    state = observer
    if stage == "submission":
        state.submit(bad_future)
    else:
        future = ManualFuture(state.node)
        handle, result = state.handle()
        handle.get_result_async.side_effect = None
        handle.get_result_async.return_value = bad_future
        future.complete(handle)
        state.submit(future)
    state.node._tick()
    assert state.events[-1]["event"] == "result_unavailable"
    assert state.events[-1]["error_stage"] == (
        "goal_response" if stage == "submission" else "result_response")
    assert state.node._nav_goals == {}


@pytest.mark.parametrize("error", [RuntimeError("action failed"), TypeError("invalid action"),
                                   AttributeError("missing interface")])
def test_result_request_failures_are_not_retried(observer, error):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    handle.get_result_async.side_effect = error
    future.complete(handle)
    state.submit(future)
    state.node._tick()
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted", "result_unavailable"]
    assert state.events[-1]["error_stage"] == "result_request"
    handle.get_result_async.assert_called_once()


def test_multiple_goals_accept_and_finish_out_of_order(observer):
    state = observer
    a, b = ManualFuture(state.node), ManualFuture(state.node)
    ha, ra = state.handle(uuid_byte=1)
    hb, rb = state.handle(uuid_byte=2)
    aid, bid = state.submit(a), state.submit(b, "RIGHT")
    assert aid != bid
    b.complete(hb)
    state.node._tick()
    assert event_names(state, aid) == ["submission_requested"]
    assert event_names(state, bid) == ["submission_requested", "goal_accepted"]
    rb.complete(NS(status=4))
    state.node._tick()
    assert aid in state.node._nav_goals and bid not in state.node._nav_goals
    a.complete(ha)
    state.node._tick()
    ra.complete(NS(status=6))
    state.node._tick()
    assert event_names(state, aid) == ["submission_requested", "goal_accepted", "goal_aborted"]
    assert event_names(state, bid) == ["submission_requested", "goal_accepted", "goal_succeeded"]
    assert state.node._nav_goals == {}
    assert state.node.nav.send_goal_async.call_count == 2


@pytest.mark.parametrize("a_fails", [True, False])
def test_one_rejected_or_failed_goal_does_not_block_another(observer, a_fails):
    state = observer
    a, b = ManualFuture(state.node), ManualFuture(state.node)
    ha, ra = state.handle(accepted=False, uuid_byte=1)
    hb, rb = state.handle(uuid_byte=2)
    aid, bid = state.submit(a), state.submit(b)
    a.complete(error=RuntimeError("A failed")) if a_fails else a.complete(ha)
    b.complete(hb)
    state.node._tick()
    assert aid not in state.node._nav_goals and bid in state.node._nav_goals
    rb.complete(NS(status=4))
    state.node._tick()
    assert event_names(state, aid)[-1] == ("result_unavailable" if a_fails else "goal_rejected")
    assert event_names(state, bid)[-1] == "goal_succeeded"


@pytest.mark.parametrize("shutdown_at", ["before_response", "after_accepted", "executing"])
def test_shutdown_stops_observation_without_canceling(observer, shutdown_at):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    state.submit(future)
    if shutdown_at != "before_response":
        future.complete(handle)
        if shutdown_at == "executing":
            handle.status = 2
        state.node._tick()
    else:
        future.complete(handle)
    state.node._stopping.set()
    previous = list(state.events)
    result.complete(NS(status=4))
    state.node._tick()
    assert state.events == previous
    assert handle.get_result_async.call_count == (0 if shutdown_at == "before_response" else 1)
    assert len(state.node._nav_goals) == 1  # No shutdown outcome is invented.
    state.node.nav.cancel_goal_async.assert_not_called()


def test_stop_observed_during_acceptance_logging_prevents_result_request(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    state.submit(future)

    def stop_after_acceptance(message):
        state.log(message)
        if json.loads(message)["event"] == "goal_accepted":
            state.node._stopping.set()

    state.logger.info.side_effect = stop_after_acceptance
    state.node._tick()
    handle.get_result_async.assert_not_called()
    assert event_names(state) == ["submission_requested", "goal_accepted"]


def test_result_request_already_entered_may_finish_but_no_more_observations(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    state.submit(future)

    def stop_inside_request():
        state.node._stopping.set()
        return result

    handle.get_result_async.side_effect = stop_inside_request
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted"]
    handle.get_result_async.assert_called_once()
    assert result.result_calls == 0


def test_failed_terminal_logging_retains_record_without_duplicate_requests(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    result.complete(NS(status=4))
    sid = state.submit(future)

    def unavailable_logger(message):
        if json.loads(message)["event"] == "goal_succeeded":
            raise RuntimeError("logging context invalid")
        state.log(message)

    state.logger.info.side_effect = unavailable_logger
    state.node._tick()
    assert sid in state.node._nav_goals
    assert event_names(state) == ["submission_requested", "goal_accepted"]
    state.logger.info.side_effect = state.log
    state.node._tick()
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted", "goal_succeeded"]
    handle.get_result_async.assert_called_once()
    assert state.node._nav_goals == {}


def test_observer_precedes_stale_input_gate(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle(accepted=False)
    future.complete(handle)
    state.submit(future)
    state.node.busy = False
    state.clock.now = 20.0
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_rejected"]
    state.module.ask.assert_not_called()
    state.node.get_logger().warn.assert_called_once()


def test_registering_another_goal_during_poll_does_not_mutate_snapshot(observer):
    state = observer
    a, b = ManualFuture(state.node), ManualFuture(state.node)
    aid = state.submit(a)
    a.on_done = lambda: state.submit(b)
    state.node._tick()
    assert len(state.node._nav_goals) == 2
    assert event_names(state) == ["submission_requested"]
    a.on_done = None
    state.node._tick()
    assert event_names(state) == ["submission_requested", "submission_requested"]
    assert state.events[0]["submission_id"] == aid


def test_unrelated_observer_programming_error_is_not_swallowed(observer):
    state = observer
    state.submit(ManualFuture(state.node))
    state.node._advance_nav_goal = Mock(side_effect=AssertionError("observer bug"))
    with pytest.raises(AssertionError, match="observer bug"):
        state.node._tick()


@pytest.mark.parametrize("reason", ["expired", "invalid_reply", "server_unavailable", "submission_error"])
def test_unsubmitted_decisions_create_no_records(dispatch, reason):
    module, node, clock, pending = dispatch
    if reason == "invalid_reply":
        module.ask.side_effect = None
        module.ask.return_value = Reply("model", "prompt", "bad", None, False,
                                       0.1, None, None, None, error="bad reply")
    elif reason == "server_unavailable":
        node.nav.wait_for_server.side_effect = None
        node.nav.wait_for_server.return_value = False
    elif reason == "submission_error":
        node.nav.send_goal_async.side_effect = RuntimeError("send failed")
    node._tick()
    if reason == "expired":
        clock.now += 3.0
    work = pending.pop()
    work["target"](*work["args"])
    assert node._nav_goals == {} and node._next_submission_id == 0
    data = json.loads(node.pub.publish.call_args.args[0].data)
    assert data["dispatch_status"] == reason


@pytest.mark.parametrize("done_value", [None, 1, "yes"])
def test_malformed_done_response_is_reported(observer, done_value):
    state = observer
    future = ManualFuture(state.node)
    future.done = Mock(return_value=done_value)
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["error_stage"] == "goal_response"
    assert state.node._nav_goals == {} and future.result_calls == 0


def test_future_done_ros_exception_is_reported(observer):
    state = observer
    future = ManualFuture(state.node)
    future.done = Mock(side_effect=RuntimeError("future inspection failed"))
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["error_stage"] == "goal_response"
    assert "future inspection failed" in state.events[-1]["error"]
    assert state.node._nav_goals == {}


def test_missing_result_request_interface_is_reported(observer):
    state = observer
    future = ManualFuture(state.node)
    future.complete(NS(accepted=True, status=1))
    state.submit(future)
    state.node._tick()
    assert event_names(state) == ["submission_requested", "goal_accepted", "result_unavailable"]
    assert state.events[-1]["error_stage"] == "result_request"


@pytest.mark.parametrize("status", [None, True, "2"])
def test_malformed_execution_status_is_reported(observer, status):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    handle.status = status
    future.complete(handle)
    state.submit(future)
    state.node._tick()
    assert state.events[-1]["error_stage"] == "execution_status"
    assert "goal_executing" not in event_names(state)
    handle.get_result_async.assert_called_once()


def test_local_future_cancellation_is_not_a_nav2_canceled_outcome(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    result.complete(None)  # A local cancelled Future can provide no result wrapper.
    state.submit(future)
    state.node._tick()
    assert event_names(state)[-1] == "result_unavailable"
    assert "goal_canceled" not in event_names(state)


def test_acceptance_log_failure_defers_result_request_until_recorded(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    state.submit(future)

    def log(message):
        if json.loads(message)["event"] == "goal_accepted":
            raise state.module.InvalidHandle("logger destroyed")
        state.log(message)

    state.logger.info.side_effect = log
    state.node._tick()
    handle.get_result_async.assert_not_called()
    assert event_names(state) == ["submission_requested"]
    state.logger.info.side_effect = state.log
    state.node._tick()
    state.node._tick()
    handle.get_result_async.assert_called_once()
    assert event_names(state) == ["submission_requested", "goal_accepted"]


def test_shutdown_during_done_prevents_result_read(observer):
    state = observer
    future = ManualFuture(state.node)
    handle, result = state.handle()
    future.complete(handle)
    future.on_done = state.node._stopping.set
    state.submit(future)
    state.node._tick()
    assert future.result_calls == 0
    handle.get_result_async.assert_not_called()
    assert event_names(state) == ["submission_requested"]


def test_pending_goals_do_not_prevent_new_inference(observer):
    state = observer
    state.submit(ManualFuture(state.node))
    state.node.busy = False
    state.node._tick()
    assert state.node.busy and state.node._worker is not None
    assert len(state.node._nav_goals) == 1
    assert event_names(state) == ["submission_requested"]
