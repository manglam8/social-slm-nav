"""Receipt-age gate tests with controlled clocks and no external services."""
from types import SimpleNamespace as NS
import threading
from unittest.mock import Mock

import pytest

from decision_node.freshness import input_freshness_reason, validate_input_age_limit
from decision_node.ollama_client import Reply
from test_freshness import node_module  # Reuse isolated ROS import stubs.


@pytest.mark.parametrize("odom, people, reason", [
    (None, None, "missing /odom"), (10.0, None, "missing /people"),
    (None, 10.0, "missing /odom"), (10.0, 10.0, None),
])
def test_missing_records(odom, people, reason):
    assert input_freshness_reason(10.0, odom, people, 2.0) == reason


@pytest.mark.parametrize("topic", ["/odom", "/people"])
@pytest.mark.parametrize("age", [1.5, 2.0, 2.5])
def test_each_receipt_age_boundary(topic, age):
    times = {"/odom": 10.0, "/people": 10.0}
    times[topic] = 10.0 - age
    assert input_freshness_reason(10.0, times["/odom"], times["/people"], 2.0) == (
        f"stale {topic}" if age > 2.0 else None)


@pytest.mark.parametrize("value", [0, -1, True, False, float("nan"), float("inf"),
                                   -float("inf"), None, "2"])
def test_invalid_age_limits(value):
    with pytest.raises(ValueError, match="positive finite"):
        validate_input_age_limit(value)


@pytest.mark.parametrize("value", [0.1, 2, 2.0])
def test_valid_age_limits(value):
    validate_input_age_limit(value)


def odom(x=0.0, frame_id="map", child_frame_id="base_link"):
    return NS(header=NS(frame_id=frame_id), child_frame_id=child_frame_id,
              pose=NS(pose=NS(position=NS(x=x, y=0.0),
                              orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
              twist=NS(twist=NS(linear=NS(x=0.5))))


def crowd(x=3.0, frame_id="map"):
    return NS(header=NS(frame_id=frame_id),
              people=[NS(position=NS(x=x, y=0.0), velocity=NS(x=-1.0, y=0.0))])


@pytest.fixture
def gate(node_module, monkeypatch):
    module = node_module
    node = module.A0Node.__new__(module.A0Node)
    node._state_lock = threading.Lock()
    node._stopping = threading.Event()
    node._worker = None
    node.goal_frame = "map"
    node.goal_x, node.goal_y = 10.0, 2.0  # Synthetic unit-test endpoint.
    node.pose, node.people = None, ()
    node.odom_received = node.people_received = None
    node._odom_frames = (None, None)
    node._people_frame = None
    node.busy = False
    node.phase, node.interval_s, node.max_input_age_s = 2, 2.0, 2.0
    node.max_decision_age_s = 2.0
    node.enforce_input_freshness = True
    node.enforce_decision_expiry = True
    node.radius_m = 10.0
    node.world, node.model, node.ollama_url = "world", "model", "http://unused"
    node.pub, node._send = Mock(), Mock(return_value=("submitted", 0.0))
    node.get_logger = Mock(return_value=Mock())
    node.get_clock = Mock(return_value=NS(now=lambda: NS(nanoseconds=0)))
    clock = NS(now=10.0)
    monkeypatch.setattr(module, "time", NS(monotonic=lambda: clock.now))
    pending = []
    monkeypatch.setattr(module, "threading", NS(Thread=lambda **kw:
                        NS(start=lambda: pending.append(kw), is_alive=lambda: node.busy)))
    reply = Reply("model", "prompt", '{"decision":"LEFT"}', {"decision": "LEFT"},
                  True, 0.1, None, None, None)

    def infer(*args, **kwargs):
        assert not node._state_lock.locked()
        return reply

    monkeypatch.setattr(module, "ask", Mock(side_effect=infer))
    context = Mock(__enter__=Mock(return_value=NS(ok=True)),
                   __exit__=Mock(return_value=False))
    module.PausedWorld.return_value = context
    return module, node, clock, pending


@pytest.mark.parametrize("state, reason", [
    ("neither", "missing /odom"), ("odom", "missing /people"),
    ("people", "missing /odom"), ("stale_odom", "stale /odom"),
    ("stale_people", "stale /people"),
])
@pytest.mark.parametrize("phase", [1, 2])
def test_gate_skips_without_inference_pause_or_worker(gate, state, reason, phase):
    module, node, clock, pending = gate
    node.phase = phase
    if state != "neither":
        if state != "people":
            node._on_odom(odom())
        if state != "odom":
            node._on_people(crowd())
    if state == "stale_odom":
        node.odom_received = 7.0
    if state == "stale_people":
        node.people_received = 7.0
    node._tick()
    assert not node.busy and not pending
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()
    node._send.assert_not_called()
    node.pub.publish.assert_not_called()
    node.get_logger().warn.assert_called_once_with(
        f"Skipping inference: {reason}", throttle_duration_sec=5.0)


def test_fresh_empty_crowd_is_not_missing(gate):
    module, node, clock, pending = gate
    node._on_odom(odom())
    node._on_people(NS(header=NS(frame_id="map"), people=[]))
    node._tick()
    assert node.people_received == 10.0 and node.people == ()
    assert not node.busy and not pending
    node.get_logger.assert_not_called()
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()


@pytest.mark.parametrize("enforce", [False, True])
@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("state", ["missing_odom", "missing_people", "empty", "missing_pose"])
def test_initialization_guards_with_each_freshness_policy(gate, enforce, phase, state):
    module, node, clock, pending = gate
    node.enforce_input_freshness = enforce
    node.enforce_decision_expiry = False
    node.phase = phase
    if state != "missing_odom":
        node._on_odom(odom())
    if state != "missing_people":
        node._on_people(NS(header=NS(frame_id="map"), people=[]) if state == "empty"
                        else crowd())
    if state == "missing_pose":
        node.pose = None  # A receipt alone cannot authorize goal construction.
    node._tick()
    assert not pending and not node.busy
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()
    node._send.assert_not_called()
    node.pub.publish.assert_not_called()
    if state == "empty":
        node.get_logger.assert_not_called()
    else:
        reason = "missing /people" if state == "missing_people" else "missing /odom"
        node.get_logger().warn.assert_called_once_with(
            f"Skipping inference: {reason}", throttle_duration_sec=5.0)


def test_updates_restore_eligibility_and_pair_data_with_receipts(gate):
    module, node, clock, pending = gate
    message = crowd()
    node._on_odom(odom(1.0))
    node._on_people(message)
    assert (node.pose[0], node.odom_received) == (1.0, 10.0)
    assert (node.people[0][1], node.people_received) == (3.0, 10.0)
    message.people[0].position.x = 99.0
    assert node.people[0][1] == 3.0
    clock.now = 13.0
    node._tick()
    assert not pending
    node._on_odom(odom(2.0))
    node._on_people(crowd(5.0))
    assert (node.pose[0], node.odom_received) == (2.0, 13.0)
    assert (node.people[0][1], node.people_received) == (5.0, 13.0)
    node._tick()
    assert len(pending) == 1 and node.busy
    work = pending.pop()
    work["target"](*work["args"])
    assert not node.busy
    node._send.assert_called_once_with("LEFT", 13.0)


def test_snapshot_survives_updates_and_busy_reservation_is_atomic(gate):
    module, node, clock, pending = gate
    node._on_odom(odom())
    node._on_people(crowd())
    transform = node._robot_frame

    def update_during_transform(pose, people):
        assert node.busy and not node._state_lock.locked()
        node._tick()  # Another tick cannot reserve an overlapping inference.
        node._on_odom(odom(20.0))
        node._on_people(crowd(30.0))
        assert pose[0] == 0.0 and people[0][1] == 3.0
        return transform(pose, people)

    node._robot_frame = update_during_transform
    node._tick()
    assert len(pending) == 1
    assert "3.0 m ahead" in pending[0]["args"][0]
    assert node.pose[0] == 20.0 and node.people[0][1] == 30.0


def test_callback_cannot_publish_partial_record_during_snapshot(gate):
    module, node, clock, pending = gate
    node._on_odom(odom(1.0))
    entered = threading.Event()
    real_lock = node._state_lock

    class ObservedLock:
        def __enter__(self):
            entered.set()
            real_lock.acquire()

        def __exit__(self, *args):
            real_lock.release()

    node._state_lock = ObservedLock()
    clock.now = 11.0
    with real_lock:
        worker = threading.Thread(target=node._on_odom, args=(odom(2.0),))
        worker.start()
        assert entered.wait(timeout=2.0)
        assert (node.pose[0], node.odom_received) == (1.0, 10.0)
    worker.join(timeout=2.0)
    assert not worker.is_alive()
    assert (node.pose[0], node.odom_received) == (2.0, 11.0)


@pytest.mark.parametrize("phase, failure", [
    (phase, failure) for phase in (1, 2)
    for failure in ("prompt", "ask", "publish", "send")
] + [(2, "thread_start")])
def test_busy_released_on_exception(gate, monkeypatch, phase, failure):
    module, node, clock, pending = gate
    node.phase = phase
    node._on_odom(odom())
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


def test_navigation_keeps_latest_pose_and_releases_lock_before_nav_calls(gate):
    module, node, clock, pending = gate
    node._on_odom(odom())
    node._on_people(crowd())
    node._tick()
    node._on_odom(odom(20.0))  # Robot moves after prompt capture.
    node.lookahead_m, node.offset_m = 3.0, 0.8
    node.get_clock = Mock(return_value=NS(now=lambda: NS(to_msg=lambda: "stamp")))
    node.nav = Mock()

    def wait_for_server(**kwargs):
        assert not node._state_lock.locked()
        return True

    node.nav.wait_for_server.side_effect = wait_for_server
    module.A0Node._send(node, "LEFT", 10.0)
    sent = node.nav.send_goal_async.call_args.args[0]
    assert sent.poses[0].pose.position.x == 23.0
    assert sent.poses[0].pose.position.y == 0.8
