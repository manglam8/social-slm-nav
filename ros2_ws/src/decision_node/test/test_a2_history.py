"""A2 history tests with synthetic scenes and an injected monotonic clock."""

from dataclasses import FrozenInstanceError, replace
import math
from unittest.mock import Mock

import pytest

from decision_node.a2_history import (
    HistoryInputError,
    PedestrianHistory,
    PedestrianObservation,
    ValidatedScene,
    VerifiedPublisherRun,
    absolute_speed_trend,
)


RUN = VerifiedPublisherRun("hunav", "corridor")


def person(name, stamp, speed=0):
    return PedestrianObservation(name, stamp, 3, 4, 0, speed)


def history(**options):
    defaults = dict(window_ns=100, max_gap_ns=100, wall_now=lambda: 0)
    store = PedestrianHistory(**(defaults | options))
    store.reset_run(RUN)
    return store


def accept(store, stamp, *names, now=None):
    scene = ValidatedScene(RUN, stamp, tuple(person(name, stamp) for name in names))
    return store.accept_scene(scene, now_ns=stamp if now is None else now)


def snapshot(store, name, now, cutoff=None):
    return store.snapshot(name, context=RUN, cutoff_ns=now if cutoff is None else cutoff,
                          now_ns=now)


def stamps(store, name, now, cutoff=None):
    return [p.stamp_ns for p in snapshot(store, name, now, cutoff)]


def test_reordering_and_identity_isolation_with_inclusive_cutoff():
    store = history()
    a1, b1 = person("a", 10, 1), person("b", 10, 8)
    a2, b2 = person("a", 20, 2), person("b", 20, 4)
    store.accept_scene(ValidatedScene(RUN, 10, (a1, b1)), now_ns=10)
    store.accept_scene(ValidatedScene(RUN, 20, (b2, a2)), now_ns=20)
    assert snapshot(store, "a", 20) == (a1, a2)
    assert snapshot(store, "b", 20) == (b1, b2)
    assert snapshot(store, "a", 20, cutoff=10) == (a1,)
    assert snapshot(store, "b", 20, cutoff=9) == ()


def test_missing_blank_oversized_and_duplicate_names_break_continuity():
    store = history(max_name_length=3)
    accept(store, 10, "a", "b", " b")
    accept(store, 11, "a", "a", "b", " b", None, "", "  ", "long")
    assert snapshot(store, "a", 11) == ()
    assert stamps(store, "b", 11) == [10, 11]
    assert stamps(store, " b", 11) == [10, 11]
    for invalid in (None, "", "  ", "long"):
        assert snapshot(store, invalid, 11) == ()
    accept(store, 12, "a", "abc")
    assert stamps(store, "a", 12) == [12]
    assert stamps(store, "abc", 12) == [12]
    assert snapshot(store, "b", 12) == ()


def test_valid_empty_scene_expires_missing_people():
    store = history()
    accept(store, 10, "a")
    accept(store, 11)
    assert snapshot(store, "a", 11) == ()
    accept(store, 12, "a")
    assert stamps(store, "a", 12) == [12]


def test_window_and_per_person_caps():
    store = history(window_ns=10, max_samples_per_person=2)
    for stamp in (10, 11, 12):
        accept(store, stamp, "a")
    assert stamps(store, "a", 12) == [11, 12]
    assert stamps(store, "a", 21) == [11, 12]
    assert stamps(store, "a", 22) == [12]
    assert stamps(store, "a", 23) == []


@pytest.mark.parametrize("names", [("a", "b", "c"), ("c", "b", "a")])
def test_people_cap_and_deterministic_eviction(names):
    store = history(max_people=2)
    accept(store, 10, "a", "b")
    accept(store, 11, *names)
    assert stamps(store, "a", 11) == []
    assert stamps(store, "b", 11) == [10, 11]
    assert stamps(store, "c", 11) == [11]
    accept(store, 12, "a", "b")
    assert stamps(store, "a", 12) == [12]


@pytest.mark.parametrize("names", [("a", "b"), ("b", "a")])
def test_total_cap_evicts_whole_track(names):
    store = history(max_total_samples=3)
    accept(store, 10, *names)
    accept(store, 11, *reversed(names))
    assert stamps(store, "a", 11) == []
    assert stamps(store, "b", 11) == [10, 11]
    accept(store, 12, "a")
    assert stamps(store, "a", 12) == [12]
    for stamp in (13, 14, 15):
        accept(store, stamp, "a")
    assert stamps(store, "a", 15) == [13, 14, 15]


def test_simulated_gap_expires_and_reappearance_starts_fresh():
    store = history(max_gap_ns=5)
    accept(store, 10, "a")
    assert stamps(store, "a", 15) == [10]
    assert stamps(store, "a", 16) == []
    accept(store, 17, "a")
    assert stamps(store, "a", 17) == [17]


def test_stalled_clock_expiry_replay_cannot_renew_or_resurrect():
    wall = Mock(return_value=100)
    store = history(max_gap_ns=5, wall_now=wall)
    accept(store, 10, "a", "b", now=12)
    wall.return_value = 103
    assert not accept(store, 10, "b", "a", now=12)
    assert stamps(store, "a", 12) == [10]
    wall.return_value = 104
    store.expire(now_ns=12)
    assert not accept(store, 10, "a", "b", now=12)
    assert stamps(store, "a", 12) == []
    accept(store, 13, "a")
    assert stamps(store, "a", 13) == [13]


@pytest.mark.parametrize("changed_names", [("b", "a", "c"), ("b", None)])
def test_same_stamp_conflict_including_evicted_or_name_only_change(changed_names):
    store = history(max_people=1)
    accept(store, 10, "b")
    accept(store, 11, "a", "b")
    assert not accept(store, 11, "b", "a")
    with pytest.raises(HistoryInputError, match="conflicting"):
        accept(store, 11, *changed_names)
    assert snapshot(store, "b", 11) == ()
    with pytest.raises(HistoryInputError, match="conflicting"):
        accept(store, 11, "a", "b")
    accept(store, 12, "b")
    assert stamps(store, "b", 12) == [12]


def test_same_stamp_numeric_comparison():
    store = history()
    row = person("a", 10)
    store.accept_scene(ValidatedScene(RUN, 10, (row,)), now_ns=10)
    assert not store.accept_scene(
        ValidatedScene(RUN, 10, (replace(row, vx=-0.0, x=3.0),)), now_ns=10)
    with pytest.raises(HistoryInputError, match="conflicting"):
        store.accept_scene(ValidatedScene(RUN, 10, (replace(row, vx=1),)), now_ns=10)


def test_older_scene_rejected_without_being_treated_as_clock_reset():
    store = history()
    accept(store, 10, "a")
    accept(store, 12, "a")
    with pytest.raises(HistoryInputError, match="older"):
        accept(store, 11, "b", now=13)
    assert stamps(store, "a", 13) == [10, 12]
    assert stamps(store, "b", 13) == []


def test_explicit_clock_reset_and_detected_rollback():
    store = history()
    accept(store, 20, "a")
    with pytest.raises(HistoryInputError, match="clock moved backward"):
        accept(store, 10, "a")
    assert snapshot(store, "a", 10) == ()
    accept(store, 10, "a")
    assert stamps(store, "a", 10) == [10]
    store.reset_clock()
    accept(store, 5, "a")
    assert stamps(store, "a", 5) == [5]


def test_run_reset_and_disable_even_if_labels_repeat():
    store = history()
    accept(store, 20, "a")
    next_run = VerifiedPublisherRun("hunav", "corridor")
    store.reset_run(next_run)
    with pytest.raises(HistoryInputError, match="publisher/run"):
        accept(store, 21, "a")
    assert store.snapshot("a", context=next_run, cutoff_ns=5, now_ns=5) == ()
    row = person("a", 5)
    store.accept_scene(ValidatedScene(next_run, 5, (row,)), now_ns=5)
    assert store.snapshot("a", context=next_run, cutoff_ns=5, now_ns=5) == (row,)
    store.reset_run(None)
    with pytest.raises(HistoryInputError, match="publisher/run"):
        store.snapshot("a", context=next_run, cutoff_ns=5, now_ns=5)


@pytest.mark.parametrize("changes", [
    {"x": None}, {"y": math.inf}, {"vx": math.nan}, {"vy": True},
    {"x": 10**1000}, {"vx": 1.7e308, "vy": 1.7e308},
    {"stamp_ns": 10}, {"stamp_ns": 11.0}, {"name": 123},
])
def test_invalid_row_rejects_entire_scene_atomically(changes):
    store = history()
    accept(store, 10, "a")
    scene = ValidatedScene(RUN, 11, (person("a", 11), replace(person(None, 11), **changes)))
    with pytest.raises(HistoryInputError):
        store.accept_scene(scene, now_ns=11)
    assert stamps(store, "a", 11) == [10]
    assert accept(store, 11, "a")
    assert stamps(store, "a", 11) == [10, 11]


def test_validation_marker_and_valid_time_required():
    store = history(max_gap_ns=5)
    with pytest.raises(HistoryInputError, match="validated scene"):
        store.accept_scene((person("a", 10),), now_ns=10)
    with pytest.raises(HistoryInputError, match="tuple"):
        store.accept_scene(ValidatedScene(RUN, 10, []), now_ns=10)
    with pytest.raises(HistoryInputError, match="future"):
        accept(store, 11, "a", now=10)
    with pytest.raises(HistoryInputError, match="too old"):
        accept(store, 10, "a", now=16)
    accept(store, 16, "a")
    with pytest.raises(HistoryInputError, match="clock unavailable"):
        store.expire(now_ns=0)
    assert snapshot(store, "a", 16) == ()


@pytest.mark.parametrize("kwargs", [
    {"window_ns": 0}, {"max_gap_ns": 1.5}, {"max_name_length": True},
    {"max_people": -1}, {"max_total_samples": math.inf}, {"max_samples_per_person": 0},
    {"wall_now": None},
])
def test_invalid_configuration(kwargs):
    with pytest.raises(HistoryInputError):
        history(**kwargs)


def test_returned_snapshot_is_immutable_and_independent_of_updates():
    store = history()
    accept(store, 10, "a")
    frozen = snapshot(store, "a", 10)
    with pytest.raises(FrozenInstanceError):
        frozen[0].x = 50
    with pytest.raises(TypeError):
        frozen[0] = person("b", 10)
    accept(store, 11)
    assert frozen == (person("a", 10),)


@pytest.mark.parametrize("start,end,expected", [
    (1, 1.5, "steady"), (1.5, 1, "steady"),
    (1, 1.75, "speeding up"), (1.75, 1, "slowing down"),
])
def test_absolute_speed_trend_and_deadband_boundaries(start, end, expected):
    observations = (person("a", 10, start), person("a", 20, -end))
    assert absolute_speed_trend(observations, min_span_ns=10, tolerance_mps=0.5) == expected


def test_insufficient_trend_data():
    first, last = person("a", 10), person("a", 11, 100)
    assert absolute_speed_trend((), min_span_ns=1) is None
    assert absolute_speed_trend((first,), min_span_ns=1) is None
    assert absolute_speed_trend((first, last), min_span_ns=2) is None


@pytest.mark.parametrize("second", [
    person("a", 10), person("a", 9), person("b", 11), person("a", 11, math.nan),
])
def test_trend_rejects_invalid_track(second):
    with pytest.raises(HistoryInputError):
        absolute_speed_trend((person("a", 10), second), min_span_ns=1)


def capture(store, name, now, cutoff=None, *, context=RUN):
    return store.capture(name, context=context, cutoff_ns=now if cutoff is None else cutoff,
                         now_ns=now)


def test_continuity_break_ends_every_track_and_preserves_ordering():
    store = history()
    accept(store, 10, "a", "b")
    a = capture(store, "a", 10)
    b = capture(store, "b", 10)
    store.break_continuity()
    assert not store.is_current("a", a.token, context=RUN, now_ns=10)
    assert not store.is_current("b", b.token, context=RUN, now_ns=10)
    assert not accept(store, 10, "b", "a")
    assert capture(store, "a", 10) is None
    with pytest.raises(HistoryInputError, match="older"):
        accept(store, 9, "a", now=10)
    accept(store, 11, "a")
    new = capture(store, "a", 11)
    assert new.token is not a.token
    assert new.observations == (person("a", 11),)


def test_conflict_stays_poisoned_after_break_and_until_new_clock_epoch():
    store = history()
    accept(store, 10, "a")
    first = capture(store, "a", 10)
    with pytest.raises(HistoryInputError, match="conflicting"):
        accept(store, 10, "b")
    assert not store.is_current("a", first.token, context=RUN, now_ns=10)
    store.break_continuity()
    for name in ("a", "b"):
        with pytest.raises(HistoryInputError, match="conflicting"):
            accept(store, 10, name)
    accept(store, 11, "a")
    second = capture(store, "a", 11)
    with pytest.raises(HistoryInputError, match="older"):
        accept(store, 10, "a", now=11)
    store.reset_clock()
    assert not store.is_current("a", second.token, context=RUN, now_ns=10)
    accept(store, 10, "a")
    third = capture(store, "a", 10)
    assert third.token is not first.token and third.token is not second.token


@pytest.mark.parametrize("now,wall_value,error", [
    (0, 10, "clock unavailable"),
    (10, 9, "monotonic clock moved backward"),
])
def test_clock_fault_without_confirmed_epoch_change_preserves_conflict(now, wall_value, error):
    wall = Mock(return_value=10)
    store = history(wall_now=wall)
    accept(store, 10, "a")
    with pytest.raises(HistoryInputError, match="conflicting"):
        accept(store, 10, "b")
    wall.return_value = wall_value
    with pytest.raises(HistoryInputError, match=error):
        store.expire(now_ns=now)
    wall.return_value = 10
    with pytest.raises(HistoryInputError, match="conflicting"):
        accept(store, 10, "a")


@pytest.mark.parametrize("names", [(), ("a", "a"), ("b", "a")])
def test_disappearance_ambiguity_and_eviction_each_end_lifetime(names):
    store = history(max_people=1)
    accept(store, 10, "a")
    first = capture(store, "a", 10)
    accept(store, 11, *names)
    assert capture(store, "a", 11) is None
    assert not store.is_current("a", first.token, context=RUN, now_ns=11)
    accept(store, 12, "a")
    second = capture(store, "a", 12)
    assert second.token is not first.token
    assert second.observations == (person("a", 12),)


def test_captured_token_expires_during_work_even_with_stalled_simulation():
    wall = Mock(return_value=0)
    store = history(max_gap_ns=5, wall_now=wall)
    accept(store, 10, "a")
    captured = capture(store, "a", 10)
    wall.return_value = 5
    assert store.is_current("a", captured.token, context=RUN, now_ns=10)
    wall.return_value = 6
    assert not store.is_current("a", captured.token, context=RUN, now_ns=10)
    assert not accept(store, 10, "a")
    accept(store, 11, "a")
    current = capture(store, "a", 11)
    assert current.token is not captured.token
    assert current.observations == (person("a", 11),)
    assert not store.is_current("a", captured.token, context=RUN, now_ns=11)


def test_new_run_with_same_labels_cannot_revalidate_old_token():
    store = history()
    accept(store, 10, "a")
    old = capture(store, "a", 10)
    new_run = VerifiedPublisherRun(RUN.publisher, RUN.run)
    store.reset_run(new_run)
    row = person("a", 10)
    store.accept_scene(ValidatedScene(new_run, 10, (row,)), now_ns=10)
    current = capture(store, "a", 10, context=new_run)
    assert current.token is not old.token
    assert not store.is_current("a", old.token, context=RUN, now_ns=10)
    assert not store.is_current("a", old.token, context=new_run, now_ns=10)
    assert store.is_current("a", current.token, context=new_run, now_ns=10)
    store.reset_run(None)
    assert not store.is_current("a", current.token, context=new_run, now_ns=10)


def test_capture_is_immutable_and_track_token_survives_reordering_and_sample_trimming():
    store = history(max_samples_per_person=2)
    accept(store, 10, "a", "b")
    accept(store, 11, "b", "a")
    captured = capture(store, "a", 11, cutoff=10)
    assert captured.observations == snapshot(store, "a", 11, cutoff=10)
    assert capture(store, "a", 11, cutoff=9) is None
    with pytest.raises(FrozenInstanceError):
        captured.token = object()
    with pytest.raises(FrozenInstanceError):
        captured.observations[0].vx = 10
    accept(store, 12, "a", "b")
    latest = capture(store, "a", 12)
    assert latest.token is captured.token
    assert latest.observations == (person("a", 11), person("a", 12))
    assert captured.observations == (person("a", 10),)
    assert not store.is_current("b", latest.token, context=RUN, now_ns=12)
