"""Declared-frame diagnostics, tested without ROS, TF2, network, or sleeps."""
import json
import math
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from decision_node.frame_checks import classify_frames
from decision_node.ollama_client import Reply
from test_freshness import node_module
from test_sensor_freshness import crowd, gate, odom


def test_matching_map_labels_do_not_claim_more_than_label_consistency():
    assert classify_frames("map", "base_link", "map") == ()
    # The body-frame name is intentionally not assumed or compared to map.
    assert classify_frames("map", "custom_robot_body", "map") == ()


@pytest.mark.parametrize("frames, issues", [
    (("odom", "base_link", "odom"), (
        "odometry pose frame 'odom' differs from Nav2 goal frame 'map'",)),
    (("odom", "base_link", "map"), (
        "input position frames differ: odometry='odom', pedestrian='map'",
        "odometry pose frame 'odom' differs from Nav2 goal frame 'map'")),
    (("map", "base_link", "world"), (
        "input position frames differ: odometry='map', pedestrian='world'",)),
])
def test_specific_mismatch_classification(frames, issues):
    assert classify_frames(*frames) == issues


@pytest.mark.parametrize("index, label", [(0, "odometry pose"),
                                         (1, "odometry child/twist"), (2, "pedestrian")])
@pytest.mark.parametrize("value, prefix", [(None, "missing"), ("", "empty"), ("  ", "empty")])
def test_missing_and_empty_ids(index, label, value, prefix):
    frames = ["map", "base_link", "map"]
    frames[index] = value
    assert classify_frames(*frames) == (f"{prefix} {label} frame ID",)


def test_all_missing_ids_are_reported_together():
    assert classify_frames(None, None, None) == (
        "missing odometry pose frame ID", "missing odometry child/twist frame ID",
        "missing pedestrian frame ID")


@pytest.mark.parametrize("value", [3, False, []])
def test_invalid_non_string_metadata_is_diagnostic(value):
    assert classify_frames(value, "base_link", "map") == (
        "invalid odometry pose frame ID (expected a nonempty string)",)


def test_frame_labels_are_not_normalized_or_converted():
    issues = classify_frames("/map", "base_link", "map")
    assert len(issues) == 2
    assert "odometry='/map'" in issues[0]
    assert "goal frame 'map'" in issues[1]


def test_callbacks_pair_frames_with_receipts_and_copy_header_values(gate):
    module, node, clock, pending = gate
    robot = odom(1.0, frame_id="odom", child_frame_id="robot_body")
    people = crowd(3.0, frame_id="world")
    node._on_odom(robot)
    clock.now = 11.0
    node._on_people(people)
    assert (node.pose[0], node.odom_received, node._odom_frames) == (
        1.0, 10.0, ("odom", "robot_body"))
    assert (node.people[0][1], node.people_received, node._people_frame) == (3.0, 11.0, "world")
    robot.header.frame_id = "changed"
    robot.child_frame_id = "changed_child"
    people.header.frame_id = "changed_people"
    assert node._odom_frames == ("odom", "robot_body") and node._people_frame == "world"


@pytest.mark.parametrize("topic", ["odom", "people"])
def test_concurrent_callbacks_cannot_publish_partial_frame_records(gate, topic):
    module, node, clock, pending = gate
    node._on_odom(odom(1.0))
    node._on_people(crowd(3.0))
    clock.now = 11.0
    entered = threading.Event()
    real_lock = node._state_lock
    failures = []

    class ObservedLock:
        def __enter__(self):
            entered.set()
            real_lock.acquire()

        def __exit__(self, *args):
            real_lock.release()

    node._state_lock = ObservedLock()

    def update():
        try:
            if topic == "odom":
                node._on_odom(odom(20.0, "odom", "other_body"))
            else:
                node._on_people(crowd(30.0, "world"))
        except BaseException as exc:
            failures.append(exc)

    with real_lock:
        worker = threading.Thread(target=update)
        worker.start()
        assert entered.wait(timeout=2.0)
        assert (node.pose[0], node.odom_received, node._odom_frames) == (
            1.0, 10.0, ("map", "base_link"))
        assert (node.people[0][1], node.people_received, node._people_frame) == (
            3.0, 10.0, "map")
    worker.join(timeout=2.0)
    assert not worker.is_alive() and failures == []
    if topic == "odom":
        assert (node.pose[0], node.odom_received, node._odom_frames) == (
            20.0, 11.0, ("odom", "other_body"))
    else:
        assert (node.people[0][1], node.people_received, node._people_frame) == (
            30.0, 11.0, "world")


def test_audit_uses_captured_inference_frames_despite_callback_updates(gate):
    module, node, clock, pending = gate
    node._on_odom(odom())
    node._on_people(crowd(frame_id="world"))
    audit = node._audit_frames

    def update_before_audit(stage, frames):
        assert stage == "inference_snapshot" and frames == ("map", "base_link", "world")
        assert not node._state_lock.locked()
        node._on_odom(odom(20.0, "map", "new_body"))
        node._on_people(crowd(30.0, "map"))
        audit(stage, frames)

    node._audit_frames = update_before_audit
    node._tick()
    assert len(pending) == 1
    assert "3.0 m ahead" in pending[0]["args"][0]
    warning = node.get_logger().warn.call_args.args[0]
    assert "inference_snapshot" in warning and "people='world'" in warning
    assert "input position frames differ" in warning
    assert node._people_frame == "map" and node._odom_frames == ("map", "new_body")


@pytest.fixture
def frame_dispatch(gate):
    module, node, clock, pending = gate
    node._send = module.A0Node._send.__get__(node)
    node.lookahead_m, node.offset_m = 3.0, 0.8
    node.get_clock = Mock(return_value=NS(
        now=lambda: NS(nanoseconds=0, to_msg=lambda: "stamp")))
    node.nav = Mock()

    def submit(goal):
        assert not node._state_lock.locked()
        return NS(done=lambda: False, result=Mock())

    node.nav.send_goal_async.side_effect = submit
    return gate


@pytest.mark.parametrize("phase", [1, 2])
@pytest.mark.parametrize("decision, side", [("LEFT", 0.8), ("RIGHT", -0.8), ("STRAIGHT", 0.0)])
@pytest.mark.parametrize("yaw", [0.0, math.pi / 2])
def test_mismatches_warn_but_preserve_inference_waypoints_and_dispatch(
        frame_dispatch, phase, decision, side, yaw):
    module, node, clock, pending = frame_dispatch
    node.phase = phase
    robot = odom(frame_id="odom")
    robot.pose.pose.orientation.z = math.sin(yaw / 2)
    robot.pose.pose.orientation.w = math.cos(yaw / 2)
    node._on_odom(robot)
    # Remain 3 m ahead in either orientation, despite deliberately mismatched labels.
    people = crowd(frame_id="map")
    people.people[0].position.x = 3.0 * math.cos(yaw)
    people.people[0].position.y = 3.0 * math.sin(yaw)
    node._on_people(people)
    module.ask.side_effect = None
    module.ask.return_value = Reply("model", "prompt", json.dumps({"decision": decision}),
                                    {"decision": decision}, True, 0.1, None, None, None)

    def warn(*args, **kwargs):
        assert not node._state_lock.locked()
        assert kwargs == {"throttle_duration_sec": 5.0}

    node.get_logger().warn.side_effect = warn
    node._tick()
    if phase == 2:
        work = pending.pop()
        work["target"](*work["args"])
    module.ask.assert_called_once()
    node.nav.send_goal_async.assert_called_once()
    goal = node.nav.send_goal_async.call_args.args[0]
    position = goal.poses[0].pose.position
    if yaw == 0.0:
        assert position.x == 3.0 and position.y == side
    else:
        assert math.isclose(position.x, -side, abs_tol=1e-12)
        assert math.isclose(position.y, 3.0, abs_tol=1e-12)
    assert goal.poses[0].header.frame_id == "map"
    assert len(goal.poses) == 2
    avoidance, endpoint = goal.poses
    assert avoidance is not endpoint
    assert endpoint.pose.position.x == node.goal_x
    assert endpoint.pose.position.y == node.goal_y
    for pose in goal.poses:
        assert pose.header.frame_id == node.goal_frame
        assert pose.header.stamp == "stamp"
        q = pose.pose.orientation
        assert math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1.0)
        assert math.isclose(q.z, math.sin(yaw / 2))
        assert math.isclose(q.w, math.cos(yaw / 2))
    data = json.loads(node.pub.publish.call_args.args[0].data)
    assert data == {
        "metadata_error": None,
        "t": 0.0, "phase": phase, "paused_ok": True, "model": "model",
        "prompt": module.ask.call_args.args[1], "raw": json.dumps({"decision": decision}),
        "decision": decision, "valid": True, "wall_s": 0.1,
        "total_duration_s": None, "error": None,
        "inference_age_s": 0.0 if phase == 2 else None, "decision_outdated": False,
        "dispatch_status": "submitted", "dispatch_check_age_s": 0.0 if phase == 2 else None,
    }
    warnings = node.get_logger().warn.call_args_list
    assert len(warnings) == 2
    assert "inference_snapshot" in warnings[0].args[0]
    assert "dispatch_latest_pose" in warnings[1].args[0]
    assert all("Nav2_goal='map'" in call.args[0] for call in warnings)
    assert not node.busy


def test_dispatch_audits_latest_pose_frame_after_inference(frame_dispatch):
    module, node, clock, pending = frame_dispatch
    node._on_odom(odom())
    node._on_people(crowd())
    node._tick()
    node.get_logger.assert_not_called()  # Matching captured labels need no warning.
    node._on_odom(odom(20.0, "odom", "other_body"))
    work = pending.pop()
    work["target"](*work["args"])
    warning = node.get_logger().warn.call_args.args[0]
    assert "dispatch_latest_pose" in warning and "odom_pose='odom'" in warning
    assert "odom_child/twist='other_body'" in warning
    goal = node.nav.send_goal_async.call_args.args[0]
    assert goal.poses[0].pose.position.x == 23.0
    assert goal.poses[0].header.frame_id == "map"


def test_missing_headers_are_stored_as_unknown_not_assumed_map(gate):
    module, node, clock, pending = gate
    robot, people = odom(), crowd()
    del robot.header
    del robot.child_frame_id
    del people.header
    node._on_odom(robot)
    node._on_people(people)
    assert node._odom_frames == (None, None) and node._people_frame is None
    node._tick()
    assert len(pending) == 1  # Missing metadata does not gate inference.
    warning = node.get_logger().warn.call_args.args[0]
    assert "missing odometry pose" in warning
    assert "missing odometry child/twist" in warning and "missing pedestrian" in warning


@pytest.mark.parametrize("error_name", ["RuntimeError", "InvalidHandle"])
def test_diagnostic_logging_failure_does_not_change_dispatch(frame_dispatch, error_name):
    module, node, clock, pending = frame_dispatch
    node._on_odom(odom(frame_id="odom"))
    node._on_people(crowd())
    exception = RuntimeError if error_name == "RuntimeError" else module.InvalidHandle
    node.get_logger().warn.side_effect = exception("logger unavailable")
    node._tick()
    work = pending.pop()
    work["target"](*work["args"])
    node.nav.send_goal_async.assert_called_once()
    assert json.loads(node.pub.publish.call_args.args[0].data)["dispatch_status"] == "submitted"
    assert not node.busy


def test_audit_stops_without_ros_access_after_shutdown(gate):
    module, node, clock, pending = gate
    node._stopping.set()
    node._audit_frames("inference_snapshot", (None, None, None))
    node.get_logger.assert_not_called()
    node._tick()
    assert not pending


def test_shutdown_during_logger_lookup_prevents_warning_and_worker(gate):
    module, node, clock, pending = gate
    node._on_odom(odom(frame_id="odom"))
    node._on_people(crowd())
    logger = Mock()

    def stop_before_warning():
        assert not node._state_lock.locked()
        node._stopping.set()
        return logger

    node.get_logger.side_effect = stop_before_warning
    node._tick()
    logger.warn.assert_not_called()
    assert not pending and not node.busy
    module.ask.assert_not_called()


def test_custom_goal_frame_controls_pose_and_diagnostics(frame_dispatch):
    module, node, clock, pending = frame_dispatch
    node.goal_frame = "corridor"
    node._on_odom(odom(frame_id="corridor"))
    node._on_people(crowd(frame_id="corridor"))
    assert node._send("LEFT", clock.now)[0] == "submitted"
    goal = node.nav.send_goal_async.call_args.args[0]
    pose, endpoint = goal.poses
    assert endpoint.header.frame_id == "corridor"
    assert endpoint.header.stamp is pose.header.stamp
    assert endpoint.pose.position.x == node.goal_x
    assert endpoint.pose.position.y == node.goal_y
    assert pose.header.frame_id == "corridor"
    assert pose.pose.position.x == 3.0 and pose.pose.position.y == 0.8
    node.get_logger.assert_not_called()
    node._on_odom(odom(frame_id="map"))
    node._send("RIGHT", clock.now)
    warning = node.get_logger().warn.call_args.args[0]
    assert "Nav2_goal='corridor'" in warning
    assert "differs from Nav2 goal frame 'corridor'" in warning
