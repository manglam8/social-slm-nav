"""Fail-closed A1 observation gate. Pure Python; caller owns synchronization.

Only verified simulation-time observations are supported. Exact nanosecond
matching deliberately avoids interpolation, extrapolation and clock conversion.
A configuration assertion cannot prove publisher correctness: live integration
must establish stamp semantics and velocity units before enabling the contract.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import math
import time


VERIFIED_CONTRACT = "verified_sim_time"


class A1Unavailable(ValueError):
    """An observation or scene cannot safely support A1 inference/navigation."""


def stamp_ns(stamp) -> int:
    """Read a positive ROS-style observation stamp; zero means unavailable."""
    sec, nanosec = stamp.sec, stamp.nanosec
    if (type(sec) is not int or type(nanosec) is not int or sec < 0
            or not 0 <= nanosec < 1_000_000_000):
        raise A1Unavailable("invalid observation timestamp")
    result = sec * 1_000_000_000 + nanosec
    if result == 0:
        raise A1Unavailable("zero observation timestamp")
    return result


def finite(*values):
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        raise A1Unavailable("missing or nonfinite numeric input")


def velocity_in_map(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    """Rotate base_link-origin planar velocity into map axes (no translation)."""
    finite(vx, vy, yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    result = c * vx - s * vy, s * vx + c * vy
    finite(*result)
    return result


@dataclass(frozen=True)
class PeopleIdentity:
    """Names aligned with one accepted People snapshot. Instance identity is its revision."""

    names: tuple[str | None, ...]
    context: object | None


@dataclass(frozen=True)
class Scene:
    stamp_ns: int
    epoch: int
    people: tuple
    velocity_base: tuple[float, float]
    wall_deadline_ns: int
    identity: PeopleIdentity | None = None


class A1Runtime:
    """Bounded exact-match history; all calls must share the node state lock.

    Odometry must describe base_link-origin planar twist in base_link, referenced
    to odom. Pedestrian positions and absolute velocities must use map axes.
    Both stamps and m/s must use the same simulation-second basis as ROS time.
    map and odom must have a stable rigid relationship, not moving references.
    Out-of-order odometry is rejected, duplicate stamps replace deterministically.
    Invalid messages invalidate outstanding scenes, rather than retaining stale
    eligibility. Clock jumps invalidate both streams and all outstanding scenes.
    """

    def __init__(self, *, contract="unverified", max_age_s=0.5, history_size=100,
                 wall_now=time.monotonic_ns, capture_names=False):
        if contract not in ("unverified", VERIFIED_CONTRACT):
            raise ValueError("a1_input_contract must be unverified or verified_sim_time")
        finite(max_age_s)
        if max_age_s <= 0 or max_age_s > 60:
            raise ValueError("a1_max_observation_age_s must be in (0, 60]")
        if type(history_size) is not int or not 1 <= history_size <= 10000:
            raise ValueError("a1_history_size must be an integer in [1, 10000]")
        self.contract = contract
        self.max_age_ns = int(max_age_s * 1e9)
        if self.max_age_ns < 1:
            raise ValueError("observation age must be at least one nanosecond")
        self.history_size = history_size
        self.wall_now = wall_now
        self.epoch = 0
        self.clock_epoch = 0
        self.capture_names = capture_names
        self.last_now = None
        self.people = None
        self.people_identity = None
        self.odometry = OrderedDict()

    def reset(self, *, new_clock=True):
        self.epoch += 1
        if new_clock:
            self.clock_epoch += 1
        self.people = None
        self.people_identity = None
        self.odometry.clear()
        self.last_now = None

    def observe_clock(self, now_ns):
        if type(now_ns) is not int or now_ns <= 0:
            self.reset(new_clock=False)
            raise A1Unavailable("simulation clock unavailable")
        if self.last_now is not None and now_ns < self.last_now:
            self.reset()
        self.last_now = now_ns

    def _age(self, stamp, now):
        if stamp > now:
            raise A1Unavailable("future observation or incompatible clock domain")
        if now - stamp > self.max_age_ns:
            raise A1Unavailable("stale observation")

    def _contract(self):
        if self.contract != VERIFIED_CONTRACT:
            raise A1Unavailable("publisher simulation-time/velocity contract is unverified")

    def accept_people(self, msg, now_ns, *, context=None):
        self.observe_clock(now_ns)
        try:
            self._contract()
            if msg.header.frame_id != "map":
                raise A1Unavailable("people frame must equal map")
            stamp = stamp_ns(msg.header.stamp)
            self._age(stamp, now_ns)
            if self.people is not None and stamp < self.people[0]:
                raise A1Unavailable("out-of-order people observation")
            people = tuple(msg.people) if self.capture_names else msg.people
            records = tuple((i, p.position.x, p.position.y, p.velocity.x, p.velocity.y)
                            for i, p in enumerate(people))
            for record in records:
                finite(*record[1:])
            deadline = self.wall_now() + self.max_age_ns - (now_ns - stamp)
            if self.people is not None and stamp == self.people[0]:
                deadline = min(deadline, self.people[2])
                if records != self.people[1]:
                    self.epoch += 1
            if self.capture_names:
                names = tuple(getattr(person, "name", None) for person in people)
                names = tuple(name if type(name) is str else None for name in names)
                previous = self.people_identity
                if (self.people is None or self.people[:2] != (stamp, records)
                        or previous is None or previous.names != names
                        or previous.context is not context):
                    self.people_identity = PeopleIdentity(names, context)
            self.people = stamp, records, deadline
        except (ValueError, TypeError, AttributeError, OverflowError) as exc:
            self.people = None
            self.people_identity = None
            self.epoch += 1
            raise A1Unavailable(str(exc)) from exc

    def accept_odometry(self, msg, now_ns):
        self.observe_clock(now_ns)
        try:
            self._contract()
            if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
                raise A1Unavailable("odometry requires odom parent and base_link twist origin/frame")
            stamp = stamp_ns(msg.header.stamp)
            self._age(stamp, now_ns)
            if self.odometry and stamp < next(reversed(self.odometry)):
                raise A1Unavailable("out-of-order odometry observation")
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            finite(v.x, v.y, v.z, w.x, w.y, w.z)
            if v.z != 0 or w.x != 0 or w.y != 0:
                raise A1Unavailable("only planar odometry is supported")
            deadline = self.wall_now() + self.max_age_ns - (now_ns - stamp)
            if stamp in self.odometry:
                old_vx, old_vy, old_deadline = self.odometry[stamp]
                deadline = min(deadline, old_deadline)
                if (v.x, v.y) != (old_vx, old_vy):
                    self.epoch += 1
            self.odometry[stamp] = v.x, v.y, deadline
            while self.odometry and (len(self.odometry) > self.history_size
                                    or now_ns - next(iter(self.odometry)) > self.max_age_ns):
                self.odometry.popitem(last=False)
        except (ValueError, TypeError, AttributeError, OverflowError) as exc:
            self.odometry.clear()
            self.epoch += 1
            raise A1Unavailable(str(exc)) from exc

    def scene(self, now_ns) -> Scene:
        self.observe_clock(now_ns)
        self._contract()
        if self.people is None:
            raise A1Unavailable("missing valid people observation")
        stamp, records, people_deadline = self.people
        self._age(stamp, now_ns)
        if stamp not in self.odometry:
            raise A1Unavailable("no odometry at the exact pedestrian observation time")
        vx, vy, odom_deadline = self.odometry[stamp]
        scene = Scene(stamp, self.epoch, records, (vx, vy),
                      min(people_deadline, odom_deadline), self.people_identity)
        self.check_scene(scene, now_ns)
        return scene

    def check_scene(self, scene: Scene, now_ns):
        self.observe_clock(now_ns)
        self._contract()
        if scene.epoch != self.epoch:
            raise A1Unavailable("scene invalidated by clock reset or invalid input")
        self._age(scene.stamp_ns, now_ns)
        if self.wall_now() > scene.wall_deadline_ns:
            raise A1Unavailable("scene expired in elapsed wall time")
