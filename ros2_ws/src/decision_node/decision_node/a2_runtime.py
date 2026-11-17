"""A2 scene continuity and request guards. Callers hold the node state lock."""

from collections import Counter
from dataclasses import dataclass

from decision_node.a1_runtime import A1Unavailable
from decision_node.a2_history import (
    HistoryInputError, PedestrianObservation, ValidatedScene, VerifiedPublisherRun,
)


@dataclass(frozen=True)
class HistoryRequest:
    context: VerifiedPublisherRun
    name: str
    track: object
    encounter: object


class A2Runtime:
    def __init__(self, history):
        self.history = history
        self.context = None
        self._last_verified_context = None
        self.epoch = self.clock_epoch = 0
        self.latest = self.processed = None
        self.stamp = self.signature = None
        self.selected = self.encounter = None

    def _break_continuity(self):
        self.history.break_continuity()
        self.processed = self.selected = self.encounter = None

    def sync_epoch(self, a1):
        if self.clock_epoch != a1.clock_epoch:
            self.history.reset_clock()
            self.latest = self.stamp = self.signature = None
        if self.epoch != a1.epoch:
            self._break_continuity()
        self.epoch, self.clock_epoch = a1.epoch, a1.clock_epoch

    def set_context(self, context):
        if context is self.context:
            return
        # Missing attestation suspends tracking without starting a new run.
        if context is not None and context is not self._last_verified_context:
            self.history.reset_run(context)
            self._last_verified_context = context
            self.stamp = self.signature = None
        self.context = context
        self.latest = None
        self._break_continuity()

    def observe_people(self, a1):
        identity = a1.people_identity
        if self.context is None or identity is self.latest:
            return
        if self.latest is not self.processed:
            self._break_continuity()
        stamp, records, _ = a1.people
        signature = Counter((name, *record[1:]) for name, record in zip(identity.names, records))
        if self.stamp is not None and stamp < self.stamp:
            self._break_continuity()
            self.latest = None
            return
        if stamp == self.stamp:
            if signature != self.signature:
                self.signature = None
                self._break_continuity()
        else:
            self.stamp, self.signature = stamp, signature
        self.latest = identity

    def pending(self, identity):
        return (identity is not None and identity is self.latest
                and identity.context is self.context and self.context is not None
                and self.signature is not None and identity is not self.processed)

    def discard_pending(self):
        """End continuity when the latest revision can no longer be validated."""
        self._break_continuity()
        self.processed = self.latest

    def accept(self, scene, target_index, now):
        identity = scene.identity
        if not self.pending(identity):
            return
        observations = tuple(PedestrianObservation(name, scene.stamp_ns, *record[1:])
                             for name, record in zip(identity.names, scene.people))
        try:
            self.history.accept_scene(ValidatedScene(self.context, scene.stamp_ns, observations),
                                      now_ns=now)
            name = identity.names[target_index] if target_index is not None else None
            captured = self.history.capture(name, context=self.context,
                                            cutoff_ns=scene.stamp_ns, now_ns=now)
        except HistoryInputError:
            self.discard_pending()
            return
        selected = (name, captured.token) if captured else None
        if selected != self.selected:
            self.encounter = object() if selected else None
        self.selected = selected
        self.processed = identity

    def capture(self, scene, target_index, now):
        identity = scene.identity
        if identity is None or identity is not self.processed or self.selected is None:
            return None, None
        name = identity.names[target_index]
        try:
            captured = self.history.capture(name, context=self.context,
                                            cutoff_ns=scene.stamp_ns, now_ns=now)
        except HistoryInputError:
            self._break_continuity()
            return None, None
        if captured is None or (name, captured.token) != self.selected:
            return None, None
        return captured.observations, HistoryRequest(self.context, name, captured.token, self.encounter)

    def check(self, request, identity, now):
        try:
            current = (request.encounter is self.encounter and identity is self.processed
                       and self.history.is_current(request.name, request.track,
                                                   context=request.context, now_ns=now))
        except HistoryInputError as exc:
            self._break_continuity()
            raise A1Unavailable("A2 history clock unavailable") from exc
        if not current:
            raise A1Unavailable("A2 selected encounter is no longer current")
