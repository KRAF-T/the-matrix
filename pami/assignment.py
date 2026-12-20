"""Versioned path assignments between the team station and the PAMIs (radio protocol, transport-free).

The station decides, for every PAMI, either a prepared path or "stay home" (``path_id`` None).  Every decision
carries a version ``(decided_at_s, seq)``: the simulated match time of the decision and a counter of the station.
Sim time is monotonic across station restarts, so a restarted station never goes backwards; ``seq`` orders two
decisions taken at the same instant.

Messages (radio payloads, JSON):

    station -> PAMI  {"type": "assign", "version": [t, seq], "path_id": "far/opp_far" | null}
    PAMI -> station  {"type": "ack",   "version": [t, seq], "path_id": ...}            applied (or duplicate)
                     {"type": "nack",  "version": [t, seq], "path_id": ..., "reason": ...}   refused
                     {"type": "stale", "version": [t, seq], "current": [t, seq] | null}       older than what it has

Rules on the PAMI side (``AssignmentState.receive``):

* a newer version replaces the previous one, including by "stay home": an old assignment never survives a
  revocation that arrived;
* the same version again (radio duplicate or resend) is acknowledged again and changes nothing;
* an older version (late, reordered or duplicated copy) is answered ``stale`` and ignored;
* a message older than ``max_age_s`` when it is received is refused (``expired``), whatever its version;
* after departure no assignment is accepted any more (``already running``): the station's last change is
  before the release time.

The station resends its current decision until the matching ack arrives (``StationAssignments``).  If the radio is
lost, a PAMI keeps the last decision it received; with none at all it may use its on-board default plan
(``pami.controller.PamiPolicy.autonomous_fallback``).  A revocation that never reaches the PAMI cannot be honoured:
the station knows it, because the ack for that version never comes.
"""
from __future__ import annotations

from dataclasses import dataclass, field


def version_key(value):
    """``[t, seq]`` -> comparable tuple, time rounded to the microsecond as on the wire; malformed -> None.

    JSON transports may turn ``seq`` into a float (Godot does): it is converted back to an integer.
    """
    try:
        t, seq = value
        if float(seq) != int(seq):
            return None
        return round(float(t), 6), int(seq)
    except (TypeError, ValueError, OverflowError):
        return None


def as_list(key):
    return None if key is None else [key[0], key[1]]


@dataclass
class AssignmentState:
    """What a PAMI has been told.  ``version`` None: nothing received yet."""
    max_age_s: float = 2.0
    version: tuple | None = None
    path_id: str | None = None
    counts: dict = field(default_factory=lambda: {"applied": 0, "duplicate": 0, "stale": 0, "expired": 0,
                                                  "refused": 0, "malformed": 0})

    @property
    def received(self):
        return self.version is not None

    def receive(self, payload, sent_time_s, received_time_s, accept, locked_reason=None):
        """Handle one ``assign`` payload.  ``accept(path_id)`` -> refusal reason or None (path validity).

        ``locked_reason``: when set, new versions are refused with it (the PAMI has left).
        Returns ``(reply payload, changed)``.
        """
        key = version_key(payload.get("version"))
        path_id = payload.get("path_id")
        if key is None or not (path_id is None or isinstance(path_id, str)):
            self.counts["malformed"] += 1
            return {"type": "nack", "version": payload.get("version"), "path_id": path_id, "reason": "malformed"}, False
        if received_time_s - sent_time_s > self.max_age_s:
            self.counts["expired"] += 1
            return {"type": "nack", "version": as_list(key), "path_id": path_id, "reason": "expired"}, False
        if self.version is not None and key < self.version:
            self.counts["stale"] += 1
            return {"type": "stale", "version": as_list(key), "current": as_list(self.version)}, False
        if self.version is not None and key == self.version:
            self.counts["duplicate"] += 1
            if path_id != self.path_id:          # same version, different content: a station bug, never apply
                return {"type": "nack", "version": as_list(key), "path_id": path_id, "reason": "conflicting version"}, False
            return {"type": "ack", "version": as_list(key), "path_id": path_id}, False
        reason = locked_reason or (accept(path_id) if path_id is not None else None)
        if reason:
            self.counts["refused"] += 1
            return {"type": "nack", "version": as_list(key), "path_id": path_id, "reason": reason}, False
        self.version, self.path_id = key, path_id
        self.counts["applied"] += 1
        return {"type": "ack", "version": as_list(key), "path_id": path_id}, True


@dataclass
class PamiLinkState:
    path_id: str | None = None
    version: tuple | None = None
    sent_at_s: float | None = None
    sends: int = 0
    acked: tuple | None = None          # version of the last matching ack
    ack_latency_s: float | None = None
    refused: str | None = None          # reason of a nack for the current version


@dataclass
class StationAssignments:
    """Station side: one current decision per PAMI, resent until acknowledged."""
    resend_after_s: float = 0.3
    seq: int = 0
    links: dict = field(default_factory=dict)
    counts: dict = field(default_factory=lambda: {"decisions": 0, "sends": 0, "resends": 0, "acks": 0,
                                                  "duplicate_acks": 0, "old_acks": 0, "mismatched_acks": 0,
                                                  "nacks": 0, "stale": 0})

    def decide(self, now_s, assignment, pamis):
        """Record a decision for every PAMI in ``pamis``; a PAMI absent from ``assignment`` stays home.

        Only PAMIs whose target changed get a new version.  Returns the ids that changed.
        """
        changed = []
        for pami_id in pamis:
            link = self.links.setdefault(pami_id, PamiLinkState())
            path_id = assignment.get(pami_id)
            if link.version is not None and path_id == link.path_id:
                continue
            self.seq += 1
            link.path_id, link.version = path_id, version_key((now_s, self.seq))
            link.sent_at_s, link.sends, link.acked, link.ack_latency_s, link.refused = None, 0, None, None, None
            self.counts["decisions"] += 1
            changed.append(pami_id)
        return changed

    def due(self, now_s):
        """[(pami_id, payload)] to send now: never sent, or unacknowledged for ``resend_after_s``."""
        out = []
        for pami_id, link in self.links.items():
            if link.version is None or link.acked == link.version or link.refused:
                continue
            if link.sent_at_s is not None and now_s - link.sent_at_s < self.resend_after_s:
                continue
            self.counts["resends" if link.sends else "sends"] += 1
            link.sent_at_s, link.sends = now_s, link.sends + 1
            out.append((pami_id, {"type": "assign", "version": as_list(link.version), "path_id": link.path_id}))
        return out

    def on_reply(self, pami_id, payload, now_s):
        """Check an ack / nack / stale against the current decision.  Returns a short verdict for the log."""
        link = self.links.get(pami_id)
        kind = payload.get("type")
        key = version_key(payload.get("version"))
        if link is None or link.version is None or key is None:
            self.counts["mismatched_acks"] += 1
            return "unexpected"
        if kind == "stale":
            self.counts["stale"] += 1
            current = version_key(payload.get("current"))
            # The PAMI holds a version we never issued in this run (station restarted with an older clock?).
            return "pami_ahead" if current is not None and current > link.version else "stale_copy"
        if key != link.version:
            self.counts["old_acks"] += 1
            return "old_version"
        if payload.get("path_id") != link.path_id:
            self.counts["mismatched_acks"] += 1
            return "path_mismatch"
        if kind == "nack":
            self.counts["nacks"] += 1
            link.refused = str(payload.get("reason", ""))
            return "refused"
        if link.acked == link.version:
            self.counts["duplicate_acks"] += 1
            return "duplicate"
        self.counts["acks"] += 1
        link.acked = link.version
        if link.sent_at_s is not None:
            link.ack_latency_s = now_s - link.version[0]
        return "confirmed"

    def pending(self):
        """PAMI ids whose current decision is not confirmed (unacknowledged or refused)."""
        return sorted(i for i, link in self.links.items() if link.version is not None and link.acked != link.version)

    def summary(self):
        return {"counts": dict(self.counts),
                "pamis": {i: {"path_id": l.path_id, "version": as_list(l.version), "confirmed": l.acked == l.version,
                              "sends": l.sends, "refused": l.refused,
                              "ack_latency_s": None if l.ack_latency_s is None else round(l.ack_latency_s, 3)}
                          for i, l in sorted(self.links.items())}}
