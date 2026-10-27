"""Controlled worker lifecycle tests: no sleeps, network, or running ROS graph."""
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from test_freshness import node_module
from test_sensor_freshness import crowd, gate, odom
from test_shutdown import lifecycle


class ControlledWorker:
    """Explicitly scheduled daemon stand-in; join never waits on wall time."""

    def __init__(self, *, target, args, daemon):
        assert daemon
        self.target, self.args = target, args
        self.alive = False
        self.on_start = None
        self.on_join = None
        self.joins = []

    def start(self):
        self.alive = True
        if self.on_start:
            self.on_start()

    def run(self):
        assert self.alive
        try:
            self.target(*self.args)
        finally:
            self.alive = False

    def is_alive(self):
        return self.alive

    def join(self, *, timeout=None):
        self.joins.append(timeout)
        if self.on_join:
            self.on_join()


@pytest.fixture
def lifecycle_worker(gate, monkeypatch):
    module, node, clock, pending = gate
    workers = []

    def make_worker(**kwargs):
        worker = ControlledWorker(**kwargs)
        workers.append(worker)
        return worker

    monkeypatch.setattr(module, "threading", NS(
        Thread=make_worker, current_thread=threading.current_thread))
    node._send = module.A0Node._send.__get__(node)
    node.lookahead_m, node.offset_m = 3.0, 0.8
    node.get_clock = Mock(return_value=NS(
        now=lambda: NS(nanoseconds=10_000_000_000, to_msg=lambda: "stamp")))
    node.nav = Mock()

    def unlocked(*args, **kwargs):
        assert not node._state_lock.locked()
        return True

    node.nav.wait_for_server.side_effect = unlocked
    node.nav.send_goal_async.side_effect = lambda goal: (
        unlocked(goal), NS(done=lambda: False, result=Mock()))[1]
    node.pub.publish.side_effect = unlocked
    node._on_odom(odom())
    node._on_people(crowd())
    return NS(module=module, node=node, clock=clock, workers=workers)


def start(state):
    state.node._tick()
    worker = state.workers[-1]
    assert state.node._worker is worker
    assert state.node.busy and worker.is_alive()
    return worker


def assert_abandoned(state):
    state.node.pub.publish.assert_not_called()
    state.node.nav.send_goal_async.assert_not_called()
    assert not state.node.busy


@pytest.mark.parametrize("freshness", [False, True])
@pytest.mark.parametrize("expiry", [False, True])
def test_flags_preserve_worker_reservation_and_shutdown(lifecycle_worker, freshness, expiry):
    state = lifecycle_worker
    state.node.enforce_input_freshness = freshness
    state.node.enforce_decision_expiry = expiry
    worker = start(state)
    state.node._tick()
    assert state.workers == [worker]  # No overlapping worker.
    assert not state.node.prepare_shutdown()
    assert worker.joins == [None]
    worker.run()
    assert not worker.is_alive()
    state.module.ask.assert_not_called()
    assert_abandoned(state)


def test_shutdown_before_reservation_prevents_worker(lifecycle_worker):
    state = lifecycle_worker
    assert state.node.prepare_shutdown()
    state.node._tick()
    assert state.workers == [] and not state.node.busy
    state.module.ask.assert_not_called()


def test_shutdown_after_reservation_before_registration(lifecycle_worker):
    state = lifecycle_worker
    transform = state.node._robot_frame

    def shutdown_during_preparation(pose, people):
        assert state.node.busy
        assert state.node.prepare_shutdown()
        return transform(pose, people)

    state.node._robot_frame = shutdown_during_preparation
    state.node._tick()
    assert state.workers == [] and not state.node.busy
    state.module.ask.assert_not_called()


def test_shutdown_after_registration_before_inference(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    assert not state.node.prepare_shutdown()
    assert worker.joins == [None]
    worker.run()
    state.module.ask.assert_not_called()
    state.module.PausedWorld.assert_not_called()
    state.node.get_clock.assert_not_called()
    assert_abandoned(state)


def test_shutdown_during_http_discards_returned_reply(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    infer = state.module.ask.side_effect

    def blocked_http(*args, **kwargs):
        assert not state.node._state_lock.locked()
        assert not state.node.prepare_shutdown()  # Simulated worker still executing HTTP.
        return infer(*args, **kwargs)

    state.module.ask.side_effect = blocked_http
    worker.run()
    state.module.ask.assert_called_once()
    state.node.get_clock.assert_not_called()
    assert worker.joins == [None]
    assert_abandoned(state)


def test_shutdown_after_http_context_exit_before_clock_access(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    state.module.PausedWorld.return_value.__exit__.side_effect = (
        lambda *args: state.node._stopping.set())
    worker.run()
    state.module.ask.assert_called_once()
    state.node.get_clock.assert_not_called()
    assert_abandoned(state)


def test_shutdown_before_telemetry_publication(lifecycle_worker, monkeypatch):
    state = lifecycle_worker
    worker = start(state)
    original = state.module.String

    def message(**kwargs):
        state.node._stopping.set()
        return original(**kwargs)

    monkeypatch.setattr(state.module, "String", message)
    worker.run()
    state.node.nav.send_goal_async.assert_called_once()  # Submitted before stopping.
    state.node.pub.publish.assert_not_called()
    assert not state.node.busy


def test_shutdown_before_server_wait(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    pose_factory = state.module.PoseStamped.side_effect

    def prepare_pose():
        state.node._stopping.set()
        return pose_factory()

    state.module.PoseStamped.side_effect = prepare_pose
    worker.run()
    state.node.nav.wait_for_server.assert_not_called()
    assert_abandoned(state)


def test_shutdown_before_goal_submission(lifecycle_worker, monkeypatch):
    state = lifecycle_worker
    worker = start(state)
    check = state.module.decision_expiry
    calls = []

    def expiry(*args):
        calls.append(args)
        result = check(*args)
        if len(calls) == 2:
            state.node._stopping.set()
        return result

    monkeypatch.setattr(state.module, "decision_expiry", expiry)
    worker.run()
    state.node.nav.wait_for_server.assert_called_once()
    assert len(calls) == 2
    assert_abandoned(state)


@pytest.mark.parametrize("operation", ["wait_for_server", "send_goal_async"])
@pytest.mark.parametrize("raises", [False, True])
def test_shutdown_inside_nav_operation_keeps_worker_tracked(lifecycle_worker, operation, raises):
    state = lifecycle_worker
    worker = start(state)

    def in_progress(*args, **kwargs):
        assert not state.node._state_lock.locked()
        assert state.node._worker is worker
        assert not state.node.prepare_shutdown()
        if raises:
            raise RuntimeError("ROS context became invalid")
        return True

    getattr(state.node.nav, operation).side_effect = in_progress
    worker.run()
    assert worker.joins == [None]
    state.node.pub.publish.assert_not_called()
    state.node.get_logger.assert_not_called()  # No ROS logging after observed stop.
    if operation == "send_goal_async":
        state.node.nav.send_goal_async.assert_called_once()  # Already entered; not cancelled.
    else:
        state.node.nav.send_goal_async.assert_not_called()
    assert not state.node.busy


def test_join_allows_cleanup_to_acquire_state_lock(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)

    def finish_on_join():
        assert not state.node._state_lock.locked()
        worker.run()  # Its finally acquires the state lock.

    worker.on_join = finish_on_join
    assert state.node.prepare_shutdown()
    assert worker.joins == [None] and not state.node.busy
    assert state.node._worker is worker  # Retained until known terminated.


def test_incomplete_test_worker_does_not_clear_busy(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    assert not state.node.prepare_shutdown()
    assert worker.joins == [None] and worker.is_alive() and state.node.busy
    state.node._tick()
    assert len(state.workers) == 1
    worker.run()
    assert not worker.is_alive() and not state.node.busy


def test_never_joins_current_thread(lifecycle_worker, monkeypatch):
    state = lifecycle_worker
    worker = start(state)
    monkeypatch.setattr(state.module.threading, "current_thread", lambda: worker)
    assert not state.node.prepare_shutdown()
    assert worker.joins == []
    worker.run()


def test_completed_worker_allows_destruction(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    worker.run()
    state.node.nav.send_goal_async.assert_called_once()
    state.node.pub.publish.assert_called_once()
    assert not worker.is_alive() and not state.node.busy
    assert state.node.prepare_shutdown()
    assert worker.joins == [None]


def test_busy_release_cannot_hide_a_still_alive_worker(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    # Model the tiny gap after _decide's finally and before Thread.run returns.
    with state.node._state_lock:
        state.node.busy = False
    state.node._tick()
    assert len(state.workers) == 1 and state.node._worker is worker
    assert not state.node.prepare_shutdown()
    worker.run()


def test_worker_exception_releases_busy_and_join_succeeds(lifecycle_worker):
    state = lifecycle_worker
    worker = start(state)
    state.module.ask.side_effect = RuntimeError("unexpected inference error")
    with pytest.raises(RuntimeError, match="unexpected inference error"):
        worker.run()
    assert not state.node.busy and not worker.is_alive()
    assert state.node.prepare_shutdown()


def test_shutdown_cannot_miss_concurrent_worker_startup(lifecycle_worker):
    state = lifecycle_worker
    start_entered, release_start, stop_waiting = (threading.Event() for _ in range(3))
    real_lock = state.node._state_lock

    class ObservedLock:
        def __enter__(self):
            if threading.current_thread().name == "controlled-stopper":
                stop_waiting.set()
            real_lock.acquire()

        def __exit__(self, *args):
            real_lock.release()

        def locked(self):
            return real_lock.locked()

    state.node._state_lock = ObservedLock()
    factory = state.module.threading.Thread

    def make_worker(**kwargs):
        worker = factory(**kwargs)

        def paused_start():
            assert real_lock.locked()
            assert state.node._worker is worker
            start_entered.set()
            assert release_start.wait(timeout=2.0)

        worker.on_start = paused_start
        return worker

    state.module.threading.Thread = make_worker
    failures, results = [], []

    def invoke(action):
        try:
            action()
        except BaseException as exc:
            failures.append(exc)

    starter = threading.Thread(target=invoke, args=(state.node._tick,))
    stopper = threading.Thread(name="controlled-stopper", target=invoke,
                               args=(lambda: results.append(state.node.prepare_shutdown()),))
    starter.start()
    try:
        assert start_entered.wait(timeout=2.0)
        stopper.start()
        assert stop_waiting.wait(timeout=2.0)
        assert not state.node._stopping.is_set()  # Startup still owns coordination lock.
        assert state.node._worker is state.workers[0]
    finally:
        release_start.set()
        starter.join(timeout=2.0)
        if stopper.ident is not None:
            stopper.join(timeout=2.0)
    assert not starter.is_alive() and not stopper.is_alive() and failures == []
    assert results == [False] and state.node._stopping.is_set()
    worker = state.workers[0]
    assert worker.joins == [None]
    worker.run()
    assert_abandoned(state)


def test_main_destroys_only_after_actual_worker_quiescence(lifecycle_worker, lifecycle):
    state = lifecycle_worker
    worker = start(state)
    state.node.destroy_node = Mock(side_effect=lambda: (
        pytest.fail("destroyed live worker") if worker.is_alive() else None))
    lifecycle.constructor.side_effect = lambda: state.node
    worker.on_join = worker.run
    state.module.main()
    assert worker.joins == [None] and not worker.is_alive()
    state.node.destroy_node.assert_called_once_with()
    lifecycle.cleanup.assert_called_once_with()
    lifecycle.uninstall.assert_called_once_with()
    assert_abandoned(state)


def test_shutdown_waits_for_real_worker_exit_before_destruction(lifecycle_worker, lifecycle):
    state = lifecycle_worker
    entered_join, release_worker = threading.Event(), threading.Event()
    failures = []

    def inference():
        release_worker.wait()
        with state.node._state_lock:
            state.node.busy = False

    class ObservedWorker(threading.Thread):
        def join(self, timeout=None):
            assert timeout is None
            assert not state.node._state_lock.locked()
            entered_join.set()
            return super().join(timeout)

    worker = ObservedWorker(target=inference, daemon=True)
    state.node._worker, state.node.busy = worker, True
    worker.start()
    state.node.destroy_node = Mock(side_effect=lambda: (
        pytest.fail("destroyed live worker") if worker.is_alive() else None))
    lifecycle.constructor.side_effect = lambda: state.node

    def shutdown():
        try:
            state.module.main()
        except BaseException as exc:
            failures.append(exc)

    stopper = threading.Thread(target=shutdown)
    stopper.start()
    try:
        assert entered_join.wait(timeout=2.0)
        assert stopper.is_alive() and state.node._stopping.is_set()
        state.node.destroy_node.assert_not_called()
    finally:
        release_worker.set()
        stopper.join(timeout=2.0)
    assert not stopper.is_alive() and not worker.is_alive() and failures == []
    state.node.destroy_node.assert_called_once_with()
