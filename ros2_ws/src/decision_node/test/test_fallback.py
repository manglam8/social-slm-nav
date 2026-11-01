"""Once-only endpoint submission and shared worker reservation."""
import math
from types import SimpleNamespace as NS

import pytest

from conftest import crowd, robot_tf
from test_worker_lifecycle import lifecycle_worker


def empty(node):
    node._on_people(NS(header=NS(frame_id="map"), people=[]))


def tick(node, pending):
    node._tick()
    if pending:
        work = pending.pop()
        work["target"](*work["args"])


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("people", ["empty", "outside"])
@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -math.pi / 2])
def test_fallback_once_then_regular_inference(dispatch, phase, people, yaw):
    module, node, clock, pending = dispatch
    node.phase = phase
    node.tf_buffer.lookup_transform.return_value = robot_tf(yaw=yaw)
    if people == "empty":
        empty(node)
    else:
        msg = crowd(17.0 * math.cos(yaw))
        msg.people[0].position.y = 17.0 * math.sin(yaw)
        node._on_people(msg)
    tick(node, pending)
    assert node._goal_attempted and not node.busy
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()
    node.pub.publish.assert_not_called()
    node.get_logger().info.assert_called_once_with("Endpoint-only fallback dispatch: submitted")
    goal = node.nav.send_goal_async.call_args.args[0]
    assert len(goal.poses) == 1
    ps = goal.poses[0]
    assert (ps.pose.position.x, ps.pose.position.y) == (node.goal_x, node.goal_y)
    assert ps.header.frame_id == "map" and ps.header.stamp == "stamp"
    q = ps.pose.orientation
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)
    for _ in range(3):
        tick(node, pending)
    node.nav.send_goal_async.assert_called_once()
    node.tf_buffer.lookup_transform.return_value = robot_tf()
    node._on_people(crowd())
    tick(node, pending)
    assert node.nav.send_goal_async.call_count == 2
    assert len(node.nav.send_goal_async.call_args.args[0].poses) == 2
    module.ask.assert_called_once()
    node.pub.publish.assert_called_once()


def test_unavailable_server_can_recover(dispatch):
    module, node, clock, pending = dispatch
    empty(node)
    node.nav.wait_for_server.side_effect = None
    node.nav.wait_for_server.return_value = False
    tick(node, pending)
    assert not node._goal_attempted and not node.busy
    node.nav.send_goal_async.assert_not_called()
    node.nav.wait_for_server.return_value = True
    tick(node, pending)
    assert node._goal_attempted
    node.nav.send_goal_async.assert_called_once()


@pytest.mark.parametrize("outcome", ["send_exception", "rejected", "failed_future", "wait_exception"])
def test_attempt_is_invocation_not_acceptance(dispatch, outcome):
    module, node, clock, pending = dispatch
    empty(node)
    if outcome == "send_exception":
        node.nav.send_goal_async.side_effect = RuntimeError("send failed")
    elif outcome == "wait_exception":
        node.nav.wait_for_server.side_effect = RuntimeError("wait failed")
    else:
        node.nav.send_goal_async.side_effect = None
        future = node.nav.send_goal_async.return_value
        if outcome == "rejected":
            future.result.return_value = NS(accepted=False)
        else:
            future.result.side_effect = RuntimeError("future failed")
    tick(node, pending)
    attempted = outcome != "wait_exception"
    assert node._goal_attempted is attempted
    assert not node.busy
    if attempted:
        for _ in range(3):
            tick(node, pending)
        node.nav.send_goal_async.assert_called_once()
    else:
        node.nav.send_goal_async.assert_not_called()
    module.ask.assert_not_called()
    node.pub.publish.assert_not_called()


@pytest.mark.parametrize("change", ["target", "bad_frame", "missing_people", "tf_loss", "shutdown"])
def test_change_during_reservation_prevents_fallback(dispatch, change):
    module, node, clock, pending = dispatch
    empty(node)

    def wait(**kwargs):
        assert node.busy and not node._state_lock.locked()
        # Reentrant timer cannot start a competing fallback or inference.
        node._tick()
        assert not pending
        if change == "target":
            node._on_people(crowd())
        elif change == "bad_frame":
            node._on_people(crowd(frame_id="odom"))
        elif change == "missing_people":
            with node._state_lock:
                node.people = None
        elif change == "tf_loss":
            node.tf_buffer.lookup_transform.side_effect = module.TransformException("lost")
        else:
            node._stopping.set()
        return True

    node.nav.wait_for_server.side_effect = wait
    tick(node, pending)
    assert not node.busy and not node._goal_attempted
    node.nav.send_goal_async.assert_not_called()
    module.ask.assert_not_called()
    node.pub.publish.assert_not_called()
    if change == "target":
        node.nav.wait_for_server.side_effect = None
        node.nav.wait_for_server.return_value = True
        tick(node, pending)
        module.ask.assert_called_once()
        assert len(node.nav.send_goal_async.call_args.args[0].poses) == 2


def test_pending_inference_excludes_fallback_and_regular_goal_consumes_eligibility(dispatch):
    module, node, clock, pending = dispatch
    node._tick()
    assert node.busy and len(pending) == 1
    empty(node)
    node._tick()
    assert len(pending) == 1
    work = pending.pop()
    work["target"](*work["args"])
    assert node._goal_attempted
    for _ in range(3):
        tick(node, pending)
    node.nav.send_goal_async.assert_called_once()
    assert len(node.nav.send_goal_async.call_args.args[0].poses) == 2


def test_shutdown_joins_fallback_worker_before_destruction(lifecycle_worker):
    state = lifecycle_worker
    empty(state.node)
    state.node._tick()
    worker = state.workers[-1]
    worker.on_join = worker.run
    assert state.node.prepare_shutdown()
    assert worker.joins == [None] and not worker.is_alive()
    assert not state.node.busy and not state.node._goal_attempted
    state.node.nav.send_goal_async.assert_not_called()
    state.module.ask.assert_not_called()
    state.node.pub.publish.assert_not_called()


@pytest.mark.parametrize("state", ["missing_people", "bad_frame", "missing_tf"])
def test_invalid_initial_inputs_never_dispatch(dispatch, state):
    module, node, clock, pending = dispatch
    empty(node)
    if state == "missing_people":
        node.people = None
    elif state == "bad_frame":
        node._on_people(NS(header=NS(frame_id="odom"), people=[]))
    else:
        node.tf_buffer.lookup_transform.side_effect = module.TransformException("unavailable")
    tick(node, pending)
    assert not pending and not node.busy and not node._goal_attempted
    node.nav.wait_for_server.assert_not_called()
    node.nav.send_goal_async.assert_not_called()
    module.ask.assert_not_called()
    node.pub.publish.assert_not_called()


def test_target_during_submission_waits_for_reservation_release(dispatch):
    module, node, clock, pending = dispatch
    empty(node)

    def submit(goal):
        assert node.busy and node._goal_attempted
        node._on_people(crowd())
        node._tick()
        assert not pending
        module.ask.assert_not_called()
        return NS(done=lambda: False)

    node.nav.send_goal_async.side_effect = submit
    tick(node, pending)
    assert not node.busy
    node.nav.send_goal_async.assert_called_once()
    node.nav.send_goal_async.side_effect = None
    tick(node, pending)
    module.ask.assert_called_once()
    assert node.nav.send_goal_async.call_count == 2


@pytest.mark.parametrize("phase", [1, 2])
def test_fallback_endpoint_yaw_stays_zero_when_tf_rotates_during_wait(dispatch, phase):
    module, node, clock, pending = dispatch
    node.phase = phase
    empty(node)
    node.tf_buffer.lookup_transform.return_value = robot_tf(yaw=math.pi / 2)

    def rotate_while_waiting(**kwargs):
        node.tf_buffer.lookup_transform.return_value = robot_tf(yaw=-math.pi / 2)
        return True

    node.nav.wait_for_server.side_effect = rotate_while_waiting
    tick(node, pending)
    assert node.tf_buffer.lookup_transform.call_count == 3
    goal = node.nav.send_goal_async.call_args.args[0]
    assert len(goal.poses) == 1
    endpoint = goal.poses[0]
    q = endpoint.pose.orientation
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)
    assert endpoint.header.frame_id == "map" and endpoint.header.stamp == "stamp"
    assert (endpoint.pose.position.x, endpoint.pose.position.y) == (node.goal_x, node.goal_y)
    tick(node, pending)
    node.nav.send_goal_async.assert_called_once()
    module.ask.assert_not_called()
    node.pub.publish.assert_not_called()
