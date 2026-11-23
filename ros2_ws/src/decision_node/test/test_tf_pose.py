"""Map-frame TF contract and failure recovery, without a running ROS graph."""
import math
from types import SimpleNamespace as NS

import pytest

from conftest import crowd, robot_tf


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2])
def test_map_offset_and_rotation_drive_selection_and_dispatch(dispatch, yaw):
    module, node, clock, pending = dispatch
    node.goal_x = 200.0  # far enough ahead that the lane change is allowed
    # Robot is far from the odom origin. Only map coordinates are supplied.
    node.tf_buffer.lookup_transform.return_value = robot_tf(100.0, 50.0, yaw)
    person = crowd()
    person.people[0].position.x = 100 + 3 * math.cos(yaw)
    person.people[0].position.y = 50 + 3 * math.sin(yaw)
    person.people[0].velocity.x = -math.cos(yaw)
    person.people[0].velocity.y = -math.sin(yaw)
    node._on_people(person)
    node._tick()
    assert len(pending) == 1
    assert "3.0 m ahead, straight ahead, walking toward you" in pending[0]["args"][0]
    work = pending.pop()
    work["target"](*work["args"])
    assert node.tf_buffer.lookup_transform.call_count == 2
    for call in node.tf_buffer.lookup_transform.call_args_list:
        assert call.args == ("map", "base_link", "latest")
        assert not call.kwargs
    goal = node.nav.send_goal_async.call_args.args[0]
    assert len(goal.poses) == 2
    first, last = goal.poses
    assert first.pose.position.x == pytest.approx(min(100 + 3, node.goal_x))
    assert first.pose.position.y == pytest.approx(0.8)  # LEFT lane, corridor coordinates
    assert (last.pose.position.x, last.pose.position.y) == (node.goal_x, node.goal_y)
    assert all(p.header.frame_id == "map" for p in goal.poses)
    assert not hasattr(node, "pose") and not hasattr(node, "_on_odom")


def test_missing_tf_recovers_without_reusing_previous_pose(gate):
    module, node, clock, pending = gate
    node._on_people(crowd())
    assert node._map_pose() == (0.0, 0.0, 0.0)
    node.tf_buffer.lookup_transform.side_effect = module.TransformException("not connected")
    node._tick()
    assert not pending and not node.busy
    module.ask.assert_not_called()
    module.PausedWorld.assert_not_called()
    node.get_logger().warn.assert_called_once()
    assert node.get_logger().warn.call_args.kwargs == {"throttle_duration_sec": 5.0}
    node.tf_buffer.lookup_transform.side_effect = None
    node._tick()
    assert len(pending) == 1 and node.busy
    work = pending.pop()
    work["target"](*work["args"])
    module.ask.assert_called_once()
    assert not node.busy


def test_dispatch_tf_failure_does_not_submit_cached_inference_pose(dispatch):
    module, node, clock, pending = dispatch
    node._tick()  # Successful selection pose.
    node.tf_buffer.lookup_transform.side_effect = module.TransformException("lost TF")
    work = pending.pop()
    work["target"](*work["args"])
    node.nav.wait_for_server.assert_not_called()
    node.nav.send_goal_async.assert_not_called()
    module.NavigateThroughPoses.Goal.assert_not_called()
    assert '"dispatch_status": "missing_pose"' in node.pub.publish.call_args.args[0].data
    assert not node.busy


@pytest.mark.parametrize("frame", [None, "", "odom", "base_link", "/map", " map"])
def test_people_frame_must_be_exactly_map(gate, frame):
    module, node, clock, pending = gate
    node._on_people(crowd())  # A later invalid message must replace eligibility.
    msg = crowd(frame_id=frame)
    if frame is None:
        del msg.header
    node._on_people(msg)
    node._tick()
    assert not pending and not node.busy
    node.tf_buffer.lookup_transform.assert_not_called()
    module.ask.assert_not_called()
    node.get_logger().warn.assert_called_once_with(
        "Skipping inference: people frame must equal map", throttle_duration_sec=5.0)
    node._on_people(crowd())
    node._tick()
    assert len(pending) == 1


@pytest.mark.parametrize("bad", ["nan_position", "infinite_z", "zero_quaternion",
                                  "nan_quaternion", "wrong_parent", "wrong_child", "missing_transform"])
def test_invalid_transform_skips_both_inference_and_dispatch(dispatch, bad):
    module, node, clock, pending = dispatch
    tf = robot_tf()
    if bad == "nan_position":
        tf.transform.translation.x = float("nan")
    elif bad == "infinite_z":
        tf.transform.translation.z = float("inf")
    elif bad == "zero_quaternion":
        tf.transform.rotation.w = 0.0
    elif bad == "nan_quaternion":
        tf.transform.rotation.z = float("nan")
    elif bad == "wrong_parent":
        tf.header.frame_id = "odom"
    elif bad == "wrong_child":
        tf.child_frame_id = "base_footprint"
    else:
        del tf.transform
    node.tf_buffer.lookup_transform.return_value = tf
    node._tick()
    assert not pending and not node.busy
    module.ask.assert_not_called()
    assert node._send("LEFT") == "missing_pose"
    node.nav.send_goal_async.assert_not_called()
    assert all(c.kwargs == {"throttle_duration_sec": 5.0}
               for c in node.get_logger().warn.call_args_list)


def test_scaled_quaternion_yaw_is_normalized(gate):
    module, node, clock, pending = gate
    tf = robot_tf(yaw=math.pi / 2)
    tf.transform.rotation.z *= 2
    tf.transform.rotation.w *= 2
    node.tf_buffer.lookup_transform.return_value = tf
    assert node._map_pose() == pytest.approx((0, 0, math.pi / 2))
