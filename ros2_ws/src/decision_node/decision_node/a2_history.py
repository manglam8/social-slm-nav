"""Bounded history of absolute pedestrian motion. The caller owns synchronization."""

from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass, field
import hashlib
import math
import time
from typing import Callable

from decision_node.features import speed_trend


class HistoryInputError(ValueError):
    """A scene, clock reading, or configuration cannot support history."""


@dataclass(frozen=True, slots=True, eq=False)
class VerifiedPublisherRun:
    """Identity token issued by the caller after verifying the publisher and run.

    Reuse the same instance within a run. Create a fresh token on publisher
    replacement or restart, even when the publisher and run labels repeat.
    """

    publisher: str
    run: str

    def __post_init__(self):
        for label in (self.publisher, self.run):
            if type(label) is not str or not label.strip():
                raise HistoryInputError("publisher and run labels must be nonblank strings")


@dataclass(frozen=True, slots=True)
class PedestrianObservation:
    """One map-frame position (m) and absolute planar velocity (m/s).

    The scene can carry an unavailable name as None. Only observations with
    verified, unambiguous names are stored in a track.
    """

    name: str | None
    stamp_ns: int
    x: float
    y: float
    vx: float
    vy: float


@dataclass(frozen=True, slots=True)
class ValidatedScene:
    """Caller attestation of a complete, validated People snapshot.

    Construct only after validating timing, frames, units and publisher identity
    semantics upstream. Include every row, even rows with missing names.
    """

    context: VerifiedPublisherRun
    stamp_ns: int
    people: tuple[PedestrianObservation, ...]


@dataclass(frozen=True, slots=True)
class TrackSnapshot:
    """Immutable observations and an opaque token for their track lifetime."""

    observations: tuple[PedestrianObservation, ...]
    token: object


@dataclass(slots=True)
class _Track:
    observations: deque[PedestrianObservation]
    wall_deadline_ns: int
    token: object = field(default_factory=object)


def _require_int(value: int, label: str, *, minimum: int = 1) -> None:
    if type(value) is not int or value < minimum:
        raise HistoryInputError(f"{label} must be an integer >= {minimum}")


def _finite(*values: float) -> None:
    try:
        if all(type(value) in (int, float) and math.isfinite(value) for value in values):
            return
    except OverflowError:
        pass
    raise HistoryInputError("expected finite numeric values")


def _speed(observation: PedestrianObservation) -> float:
    _finite(observation.vx, observation.vy)
    speed = math.hypot(observation.vx, observation.vy)
    _finite(speed)
    return speed


class PedestrianHistory:
    """Store one verified run, with simulation and monotonic expiry.

    Time inputs and limits are integer nanoseconds. Limits are inclusive.
    Call reset_clock for a genuine clock epoch change and discard queued scenes
    from the previous epoch. Use break_continuity for same-clock invalidation.
    Poll snapshot or expire to remove expired tracks when no scenes arrive.
    """

    def __init__(
        self,
        *,
        window_ns: int = 2_000_000_000,
        max_samples_per_person: int = 32,
        max_people: int = 32,
        max_total_samples: int = 512,
        max_name_length: int = 128,
        max_gap_ns: int = 500_000_000,
        wall_now: Callable[[], int] = time.monotonic_ns,
    ):
        for label, limit in (
            ("window_ns", window_ns),
            ("max_samples_per_person", max_samples_per_person),
            ("max_people", max_people),
            ("max_total_samples", max_total_samples),
            ("max_name_length", max_name_length),
            ("max_gap_ns", max_gap_ns),
        ):
            _require_int(limit, label)
        if not callable(wall_now):
            raise HistoryInputError("wall_now must be callable")
        self._window_ns = window_ns
        self._max_per_person = min(max_samples_per_person, max_total_samples)
        self._max_people = max_people
        self._max_total = max_total_samples
        self._max_name_length = max_name_length
        self._max_gap_ns = max_gap_ns
        self._wall_now = wall_now
        self.reset_run(None)

    def reset_run(self, context: VerifiedPublisherRun | None) -> None:
        """Drop all state and select a verified run, or disable with None."""
        if context is not None and type(context) is not VerifiedPublisherRun:
            raise HistoryInputError("expected a verified publisher/run context")
        self._context = context
        self.reset_clock()

    def reset_clock(self) -> None:
        """Drop tracks and timestamp ordering state within the current run."""
        self._tracks: dict[str, _Track] = {}
        self._last_stamp: int | None = None
        self._last_digest: bytes | None = None
        self._last_now: int | None = None
        self._last_wall: int | None = None

    def break_continuity(self) -> None:
        """End all tracks while retaining clocks, ordering, and replay state.

        An identical replay of the high-water stamp cannot seed fresh tracks.
        A conflicting high-water stamp stays blocked until a newer stamp or a
        new epoch. Once older, it remains rejected by timestamp ordering.
        """
        self._tracks.clear()

    def _check_context(self, context: VerifiedPublisherRun) -> None:
        if self._context is None or context is not self._context:
            raise HistoryInputError("scene or lookup is outside the verified publisher/run")

    def _read_clocks(self, now_ns: int) -> int:
        wall_ns = self._wall_now()
        if (type(now_ns) is not int or now_ns <= 0
                or type(wall_ns) is not int or wall_ns < 0):
            self.break_continuity()
            raise HistoryInputError("clock unavailable")
        if self._last_wall is not None and wall_ns < self._last_wall:
            self.break_continuity()
            raise HistoryInputError("monotonic clock moved backward")
        if self._last_now is not None and now_ns < self._last_now:
            self.reset_clock()
            raise HistoryInputError("simulation clock moved backward")
        self._last_now, self._last_wall = now_ns, wall_ns
        return wall_ns

    def _usable_name(self, name: str | None) -> bool:
        return type(name) is str and len(name) <= self._max_name_length and bool(name.strip())

    def _prune(self, now_ns: int, wall_ns: int) -> None:
        for name, track in list(self._tracks.items()):
            observations = track.observations
            if (now_ns - observations[-1].stamp_ns > self._max_gap_ns
                    or wall_ns > track.wall_deadline_ns):
                del self._tracks[name]
                continue
            while observations and now_ns - observations[0].stamp_ns > self._window_ns:
                observations.popleft()
            if not observations:
                del self._tracks[name]

    def expire(self, *, now_ns: int) -> None:
        """Prune expired samples and tracks, including during publisher silence."""
        self._prune(now_ns, self._read_clocks(now_ns))

    def accept_scene(self, scene: ValidatedScene, *, now_ns: int) -> bool:
        """Atomically ingest one complete scene. Return False for an exact replay.

        Invalid rows reject the whole scene, except for unusable or ambiguous
        names, which are skipped. An older stamp raises without adding data.
        A conflicting replay clears all tracks and blocks reuse of that stamp.
        """
        if type(scene) is not ValidatedScene or type(scene.people) is not tuple:
            raise HistoryInputError("expected a complete validated scene with a tuple of observations")
        self._check_context(scene.context)
        _require_int(scene.stamp_ns, "scene stamp")

        # A canonical digest detects same-stamp changes even for rows evicted
        # by the memory caps. Only the digest is retained between scenes.
        rows = []
        for person in scene.people:
            if type(person) is not PedestrianObservation:
                raise HistoryInputError("expected a pedestrian observation")
            _require_int(person.stamp_ns, "observation stamp")
            if person.stamp_ns != scene.stamp_ns:
                raise HistoryInputError("observation stamp differs from scene stamp")
            if person.name is not None and type(person.name) is not str:
                raise HistoryInputError("expected a string name or None")
            _finite(person.x, person.y)
            _speed(person)
            coordinates = (person.x, person.y, person.vx, person.vy)
            rows.append(repr((person.name, tuple(value.as_integer_ratio() for value in coordinates))))
        digest = hashlib.sha256()
        for row in sorted(rows):
            digest.update(row.encode("utf-8", errors="backslashreplace"))
            digest.update(b"\n")
        signature = digest.digest()

        wall_ns = self._read_clocks(now_ns)
        if scene.stamp_ns > now_ns:
            raise HistoryInputError("scene stamp is in the future")
        if self._last_stamp is not None and scene.stamp_ns < self._last_stamp:
            raise HistoryInputError("older scene stamp")
        if scene.stamp_ns == self._last_stamp:
            self._prune(now_ns, wall_ns)
            if signature == self._last_digest:
                return False
            self.break_continuity()
            self._last_digest = None
            raise HistoryInputError("conflicting scene at repeated timestamp")

        age_ns = now_ns - scene.stamp_ns
        if age_ns > min(self._max_gap_ns, self._window_ns):
            raise HistoryInputError("scene is too old for history")
        self._prune(now_ns, wall_ns)
        counts = Counter(person.name for person in scene.people if self._usable_name(person.name))
        present = {name for name, count in counts.items() if count == 1}
        for name in self._tracks.keys() - present:
            del self._tracks[name]
        projected_counts = dict.fromkeys(present, 1)
        for name, track in self._tracks.items():
            projected_counts[name] = min(len(track.observations) + 1, self._max_per_person)
        total = sum(projected_counts.values())
        # Each candidate was seen at this stamp, so last-seen ties resolve by name.
        for name in sorted(present):
            if len(present) <= self._max_people and total <= self._max_total:
                break
            total -= projected_counts[name]
            present.remove(name)
            self._tracks.pop(name, None)

        deadline = wall_ns + self._max_gap_ns - age_ns
        for person in scene.people:
            if person.name in present:
                track = self._tracks.get(person.name)
                if track is None:
                    track = _Track(deque(maxlen=self._max_per_person), deadline)
                    self._tracks[person.name] = track
                track.observations.append(person)
                track.wall_deadline_ns = deadline

        self._last_stamp, self._last_digest = scene.stamp_ns, signature
        return True

    def snapshot(
        self, name: str | None, *, context: VerifiedPublisherRun, cutoff_ns: int, now_ns: int
    ) -> tuple[PedestrianObservation, ...]:
        """Return retained observations through cutoff_ns from the current track."""
        captured = self.capture(name, context=context, cutoff_ns=cutoff_ns, now_ns=now_ns)
        return () if captured is None else captured.observations

    def capture(
        self, name: str | None, *, context: VerifiedPublisherRun, cutoff_ns: int, now_ns: int
    ) -> TrackSnapshot | None:
        """Capture observations through an inclusive cutoff with their lifetime token.

        Return None if no eligible observations remain. Tokens are process-local
        and identify one continuous track, even as old samples are pruned.
        """
        self._check_context(context)
        _require_int(cutoff_ns, "cutoff")
        self.expire(now_ns=now_ns)
        if cutoff_ns > now_ns:
            raise HistoryInputError("cutoff is in the future")
        if not self._usable_name(name):
            return None
        track = self._tracks.get(name)
        if track is None:
            return None
        observations = tuple(person for person in track.observations if person.stamp_ns <= cutoff_ns)
        return TrackSnapshot(observations, track.token) if observations else None

    def is_current(
        self, name: str | None, token: object, *, context: VerifiedPublisherRun, now_ns: int
    ) -> bool:
        """Check whether the captured token still identifies the active track.

        An inactive run returns False. An invalid clock invalidates tracks and
        raises HistoryInputError, as it does for snapshot lookups.
        """
        if self._context is None or context is not self._context:
            return False
        self.expire(now_ns=now_ns)
        if not self._usable_name(name):
            return False
        track = self._tracks.get(name)
        return track is not None and track.token is token


def absolute_speed_trend(
    observations: tuple[PedestrianObservation, ...], *, min_span_ns: int, tolerance_mps: float = 0.1
) -> str | None:
    """Classify first-to-last absolute speed change, or return None if insufficient.

    Supply observations from one uninterrupted track, in strict timestamp order.
    """
    _require_int(min_span_ns, "min_span_ns")
    if type(observations) is not tuple:
        raise HistoryInputError("expected an immutable history snapshot")
    _finite(tolerance_mps)
    if tolerance_mps < 0:
        raise HistoryInputError("tolerance_mps must be nonnegative")
    speeds = []
    last_stamp = 0
    for person in observations:
        if type(person) is not PedestrianObservation:
            raise HistoryInputError("expected a pedestrian observation")
        if (type(person.name) is not str or not person.name.strip()
                or person.name != observations[0].name):
            raise HistoryInputError("expected one identified pedestrian track")
        _require_int(person.stamp_ns, "observation stamp")
        if person.stamp_ns <= last_stamp:
            raise HistoryInputError("history stamps must be strictly increasing")
        speeds.append(_speed(person))
        last_stamp = person.stamp_ns
    if len(speeds) < 2 or last_stamp - observations[0].stamp_ns < min_span_ns:
        return None
    return speed_trend(speeds, tolerance_mps)
