"""Observation contracts, exact synchronization and bounded history without ROS."""
import math
from types import SimpleNamespace as NS

import pytest

from decision_node.a1_runtime import A1Runtime, A1Unavailable, stamp_ns, velocity_in_map


SECOND = 1_000_000_000


def stamp(ns=10 * SECOND):
    return NS(sec=ns // SECOND, nanosec=ns % SECOND)


def people(ns=10 * SECOND, records=((3, 0, -1, 0),), frame="map"):
    return NS(header=NS(stamp=stamp(ns), frame_id=frame), people=[
        NS(position=NS(x=x, y=y), velocity=NS(x=vx, y=vy)) for x, y, vx, vy in records])


def odom(ns=10 * SECOND, vx=1, vy=0, parent="odom", child="base_link"):
    return NS(header=NS(stamp=stamp(ns), frame_id=parent), child_frame_id=child,
              twist=NS(twist=NS(linear=NS(x=vx, y=vy, z=0), angular=NS(x=0, y=0, z=0))))


def runtime(**kwargs):
    return A1Runtime(contract="verified_sim_time", wall_now=lambda: 0, **kwargs)


def populate(rt, ns=10 * SECOND):
    rt.accept_people(people(ns), ns)
    rt.accept_odometry(odom(ns), ns)
    return rt.scene(ns)


@pytest.mark.parametrize("raw", [NS(sec=0, nanosec=0), NS(sec=-1, nanosec=1),
    NS(sec=1, nanosec=-1), NS(sec=1, nanosec=SECOND), NS(sec=1.0, nanosec=0),
    NS(sec=True, nanosec=0)])
def test_invalid_stamp(raw):
    with pytest.raises(A1Unavailable):
        stamp_ns(raw)


def test_stamp_precision():
    assert stamp_ns(stamp(10 * SECOND + 1)) == 10 * SECOND + 1


@pytest.mark.parametrize("contract", ["unverified", "wall", "sim", ""])
def test_unverified_or_unknown_contract(contract):
    if contract != "unverified":
        with pytest.raises(ValueError):
            A1Runtime(contract=contract)
    else:
        rt = A1Runtime()
        with pytest.raises(A1Unavailable, match="unverified"):
            rt.accept_people(people(), 10 * SECOND)
        with pytest.raises(A1Unavailable, match="unverified"):
            rt.scene(10 * SECOND)


@pytest.mark.parametrize("kwargs", [{"max_age_s": 0}, {"max_age_s": math.nan},
    {"max_age_s": True}, {"max_age_s": 61}, {"max_age_s": 1e-12},
    {"history_size": 0}, {"history_size": 1.0}, {"history_size": 10001}])
def test_invalid_limits(kwargs):
    with pytest.raises(ValueError):
        runtime(**kwargs)


def test_age_boundary_and_no_receipt_restamping():
    rt = runtime(max_age_s=.5)
    scene = populate(rt)
    rt.check_scene(scene, 10 * SECOND + SECOND // 2)
    with pytest.raises(A1Unavailable, match="stale"):
        rt.check_scene(scene, 10 * SECOND + SECOND // 2 + 1)
    with pytest.raises(A1Unavailable, match="stale"):
        rt.accept_people(people(), 11 * SECOND)
    assert rt.people is None


@pytest.mark.parametrize("ns", [10 * SECOND + 1, 1_700_000_000 * SECOND])
def test_future_and_wall_epoch_rejected(ns):
    with pytest.raises(A1Unavailable, match="future"):
        runtime().accept_people(people(ns), 10 * SECOND)


def test_exact_matching_never_uses_nearby_velocity():
    rt = runtime()
    rt.accept_people(people(), 10 * SECOND)
    rt.accept_odometry(odom(10 * SECOND - 1), 10 * SECOND)
    with pytest.raises(A1Unavailable, match="exact"):
        rt.scene(10 * SECOND)
    rt.accept_odometry(odom(), 10 * SECOND)
    assert rt.scene(10 * SECOND).velocity_base == (1, 0)


def test_history_is_bounded_and_duplicate_replacement_is_deterministic():
    rt = runtime(history_size=2)
    for i in range(3):
        rt.accept_odometry(odom(10 * SECOND + i, vx=i), 10 * SECOND + i)
    assert tuple(rt.odometry) == (10 * SECOND + 1, 10 * SECOND + 2)
    rt.accept_odometry(odom(10 * SECOND + 2, vx=7), 10 * SECOND + 2)
    assert len(rt.odometry) == 2
    rt.accept_people(people(10 * SECOND + 2), 10 * SECOND + 2)
    assert rt.scene(10 * SECOND + 2).velocity_base == (7, 0)
    rt.accept_odometry(odom(11 * SECOND), 11 * SECOND)
    assert tuple(rt.odometry) == (11 * SECOND,)


@pytest.mark.parametrize("method,message", [
    ("accept_people", people(frame="odom")), ("accept_people", people(frame="/map")),
    ("accept_odometry", odom(parent="map")), ("accept_odometry", odom(child="base_footprint")),
    ("accept_people", people(records=((3, 0, math.nan, 0),))),
    ("accept_odometry", odom(vx=math.inf)),
    ("accept_people", NS()), ("accept_odometry", NS()),
])
def test_bad_input_invalidates_outstanding_scene(method, message):
    rt = runtime()
    scene = populate(rt)
    with pytest.raises(A1Unavailable):
        getattr(rt, method)(message, 10 * SECOND)
    with pytest.raises(A1Unavailable, match="invalidated"):
        rt.check_scene(scene, 10 * SECOND)
    with pytest.raises(A1Unavailable):
        rt.scene(10 * SECOND)


def test_missing_velocity_and_nonplanar_odometry():
    for mutate in (lambda msg: delattr(msg.twist.twist.linear, "x"),
                   lambda msg: setattr(msg.twist.twist.angular, "x", .1)):
        msg = odom()
        mutate(msg)
        with pytest.raises(A1Unavailable):
            runtime().accept_odometry(msg, 10 * SECOND)


def test_clock_reset_clears_history_and_rejects_old_scene():
    rt = runtime()
    scene = populate(rt)
    with pytest.raises(A1Unavailable):
        rt.check_scene(scene, SECOND)
    assert rt.people is None and not rt.odometry
    populate(rt, SECOND)
    with pytest.raises(A1Unavailable):
        rt.check_scene(scene, 10 * SECOND)


def test_jump_callback_reset_invalidates_even_after_clock_catches_up():
    rt = runtime()
    scene = populate(rt)
    rt.reset()
    populate(rt)
    with pytest.raises(A1Unavailable, match="invalidated"):
        rt.check_scene(scene, 10 * SECOND)


def test_wall_expiry_cannot_be_extended_by_creating_another_scene():
    wall = NS(now=0)
    rt = A1Runtime(contract="verified_sim_time", wall_now=lambda: wall.now)
    scene = populate(rt)
    wall.now = SECOND // 2
    assert rt.scene(10 * SECOND) == scene
    wall.now += 1
    with pytest.raises(A1Unavailable, match="wall"):
        rt.scene(10 * SECOND)


@pytest.mark.parametrize("method,message", [("accept_people", people(10 * SECOND - 1)),
                                            ("accept_odometry", odom(10 * SECOND - 1))])
def test_out_of_order_is_not_a_clock_reset(method, message):
    rt = runtime()
    populate(rt)
    with pytest.raises(A1Unavailable, match="out-of-order"):
        getattr(rt, method)(message, 10 * SECOND)
    assert rt.last_now == 10 * SECOND


@pytest.mark.parametrize("yaw,expected", [(0, (1, 2)), (math.pi / 2, (-2, 1)),
                                         (-math.pi / 2, (2, -1)), (math.pi, (-1, -2))])
def test_velocity_rotation(yaw, expected):
    assert velocity_in_map(1, 2, yaw) == pytest.approx(expected)


@pytest.mark.parametrize("args", [(math.nan, 0, 0), (1, math.inf, 0), (1, 0, math.nan)])
def test_bad_rotation(args):
    with pytest.raises(A1Unavailable):
        velocity_in_map(*args)


def test_duplicate_stamps_cannot_renew_expiry_and_corrections_invalidate_scenes():
    wall = NS(now=0)
    rt = A1Runtime(contract="verified_sim_time", wall_now=lambda: wall.now)
    original = populate(rt)
    wall.now = SECOND // 2
    rt.accept_people(people(), 10 * SECOND)
    rt.accept_odometry(odom(), 10 * SECOND)
    assert rt.scene(10 * SECOND) == original
    rt.accept_odometry(odom(vx=2), 10 * SECOND)
    with pytest.raises(A1Unavailable, match="invalidated"):
        rt.check_scene(original, 10 * SECOND)
    wall.now += 1
    with pytest.raises(A1Unavailable, match="wall"):
        rt.scene(10 * SECOND)


@pytest.mark.parametrize("bad_now", [0, -1, 10.0, True])
def test_unavailable_clock_invalidates_both_streams(bad_now):
    rt = runtime()
    populate(rt)
    with pytest.raises(A1Unavailable, match="clock"):
        rt.observe_clock(bad_now)
    assert rt.people is None and not rt.odometry


def test_delayed_odometry_cannot_resurrect_replaced_people_stamp():
    # Document the deliberate latest-people/exact-match limitation; no approximation.
    rt = runtime()
    populate(rt)
    newer = 10 * SECOND + SECOND // 10
    rt.accept_people(people(newer), newer)
    rt.accept_odometry(odom(), newer)
    with pytest.raises(A1Unavailable, match="exact"):
        rt.scene(newer)
    rt.accept_odometry(odom(newer), newer)
    assert rt.scene(newer).stamp_ns == newer
