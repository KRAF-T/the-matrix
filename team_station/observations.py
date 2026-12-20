"""What the team station knows about the table: analysed observations and the area actually observed.

The station never needs images.  It consumes **analysed observations** (an object of some kind at some world
position, at an acquisition time) and a **coverage**: the part of the table its sources can currently see.  Both
come from an ``ObservationSource``:

* ``CameraTagSource`` (``team_station.perception``) analyses the fixed-camera JPEG stream locally.  It is only
  the current, temporary source;
* ``BeaconSource`` (``team_station.beacons``) receives the observations and coverage grids that the team's
  beacon computers analysed (DISTRIBUTED-PERCEPTION-001, ``beacon-observation/2``): no image reaches the station;
* any other transport can feed ``PushSource``; ``from_beacon_observation`` maps one ``beacon-observation/2``
  record given as JSON.

Three states per point (``Coverage.state``): **visible** (a source sees it now, so no fresh obstacle there means
*observed free*), **occluded** (inside a source's field of view, but hidden right now by a detected object or a
masked part of the image), **unknown** (no source covers it).  The world model merges the sources: visible if
any source sees the point, else occluded if any source has it hidden, else unknown.  Only visible is free.
"""
from __future__ import annotations

import threading
from dataclasses import dataclass
from typing import Callable, Iterable, Protocol

# Obstacle radii by kind (m): circumscribed footprints, used when an observation carries none.
DEFAULT_RADIUS_M = {"robot": 0.21, "own_robot": 0.21, "opponent_robot": 0.21, "pami": 0.08, "stone": 0.06,
                    "construction": 0.12, "unknown": 0.15}


@dataclass(frozen=True)
class AnalysedObservation:
    """One object seen on the table, world frame.  ``valid`` False: the source saw something it could not use."""
    kind: str                 # own_robot | opponent_robot | pami | stone | construction | unknown
    x: float
    y: float
    time_s: float             # acquisition time, match clock
    source: str               # camera or beacon id
    radius_m: float | None = None
    identity: str | None = None
    sigma_m: float = 0.0
    valid: bool = True

    @property
    def footprint_m(self):
        return self.radius_m if self.radius_m is not None else DEFAULT_RADIUS_M.get(self.kind, DEFAULT_RADIUS_M["unknown"])


VISIBLE, OCCLUDED, UNKNOWN = "visible", "occluded", "unknown"


class Coverage(Protocol):
    def observed(self, x: float, y: float, now_s: float) -> bool:
        """True when this source can currently see an object standing at (x, y)."""

    # Optional: ``state(x, y, now_s) -> "visible" | "occluded" | "unknown"``; without it, observed() gives
    # visible or unknown.


def coverage_state(coverage, x, y, now_s):
    state = getattr(coverage, "state", None)
    if state is not None:
        return state(x, y, now_s)
    return VISIBLE if coverage.observed(x, y, now_s) else UNKNOWN


class ObservationSource(Protocol):
    name: str

    def poll(self, now_s: float) -> list[AnalysedObservation]:
        """New observations since the last call (non-blocking)."""

    def coverage(self) -> Coverage:
        ...

    def describe(self, now_s: float) -> dict:
        ...

    def close(self) -> None:
        ...


class NoCoverage:
    def observed(self, x, y, now_s):
        return False


class FunctionCoverage:
    def __init__(self, fn: Callable[[float, float, float], bool]):
        self.fn = fn

    def observed(self, x, y, now_s):
        return bool(self.fn(x, y, now_s))


class NoPerception:
    """Station without any perception: every point is unknown."""
    name = "none"

    def poll(self, now_s):
        return []

    def coverage(self):
        return NoCoverage()

    def describe(self, now_s):
        return {"source": self.name}

    def close(self):
        pass


class PushSource:
    """Thread-safe inbox for observations analysed elsewhere (radio, UDP, another process...).

    ``push(observations, coverage=None)`` may be called from any thread; ``coverage`` replaces the current one
    (a callable ``(x, y, now_s) -> bool`` or a ``Coverage``).  Without a coverage the source sees nothing, so its
    observations mark obstacles but never make an area observed free.
    """

    def __init__(self, name="push"):
        self.name = name
        self._lock = threading.Lock()
        self._inbox: list[AnalysedObservation] = []
        self._coverage: Coverage = NoCoverage()
        self.received = 0

    def push(self, observations: Iterable[AnalysedObservation], coverage=None):
        observations = list(observations)
        with self._lock:
            self._inbox.extend(observations)
            self.received += len(observations)
            if coverage is not None:
                self._coverage = coverage if hasattr(coverage, "observed") else FunctionCoverage(coverage)

    def poll(self, now_s):
        with self._lock:
            out, self._inbox = self._inbox, []
        return out

    def coverage(self):
        with self._lock:
            return self._coverage

    def describe(self, now_s):
        return {"source": self.name, "received": self.received}

    def close(self):
        pass


def station_kind(kind, identity, team):
    """Physical kind + absolute identity (schema 2) -> the station's kinds (own_robot / opponent_robot / ...)."""
    if kind != "robot":
        return kind
    owner = (identity or {}).get("team")
    return "own_robot" if owner == team else "opponent_robot" if owner else "unknown"


def from_beacon_observation(record: dict, team: str, source: str | None = None) -> AnalysedObservation | None:
    """Map one ``beacon-observation/2`` observation record (JSON) to an ``AnalysedObservation``; None if unusable.

    Read: ``kind``, ``identity`` (``object_id``, ``team``), ``position_m`` (world frame; null when not valid),
    ``acquisition_time_s``, ``valid``, ``covariance``, ``source.camera_id``.
    """
    if not record.get("valid", False) or record.get("position_m") is None:
        return None
    try:
        x, y = float(record["position_m"][0]), float(record["position_m"][1])
        t = float(record["acquisition_time_s"])
    except (KeyError, TypeError, ValueError, IndexError):
        return None
    identity = record.get("identity") if isinstance(record.get("identity"), dict) else {}
    sigma = 0.0
    covariance = record.get("covariance")
    if covariance:
        try:
            sigma = max(float(covariance[0][0]), float(covariance[1][1])) ** 0.5
        except (TypeError, ValueError, IndexError):
            sigma = 0.0
    origin = source or (record.get("source") or {}).get("camera_id") or "beacon"
    return AnalysedObservation(station_kind(str(record.get("kind", "unknown")), identity, team), x, y, t, str(origin),
                               identity=identity.get("object_id"), sigma_m=sigma)


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    radius_m: float
    label: str = ""
    time_s: float = 0.0


class WorldModel:
    """Fresh obstacles plus the union of the sources' coverage."""

    def __init__(self, sources, max_age_s=1.0):
        self.sources = list(sources)
        self.max_age_s = max_age_s
        self.latest: dict = {}           # (kind, identity or source+rounded position) -> observation
        self.ingested = 0

    def update(self, now_s):
        for source in self.sources:
            for obs in source.poll(now_s):
                self.ingest(obs)

    def ingest(self, obs: AnalysedObservation):
        if not obs.valid:
            return
        key = (obs.kind, obs.identity) if obs.identity else (obs.kind, obs.source, round(obs.x, 1), round(obs.y, 1))
        current = self.latest.get(key)
        if current is None or obs.time_s >= current.time_s:
            self.latest[key] = obs
            self.ingested += 1

    def obstacles(self, now_s):
        """Observations younger than ``max_age_s`` as obstacle discs (radius inflated by the position sigma)."""
        out = []
        for key, obs in list(self.latest.items()):
            if now_s - obs.time_s > self.max_age_s:
                del self.latest[key]
                continue
            out.append(Obstacle(obs.x, obs.y, obs.footprint_m + 2.0 * obs.sigma_m, obs.kind, obs.time_s))
        return out

    def state(self, x, y, now_s):
        """visible > occluded > unknown over the sources (module docstring)."""
        best = UNKNOWN
        for source in self.sources:
            s = coverage_state(source.coverage(), x, y, now_s)
            if s == VISIBLE:
                return VISIBLE
            if s == OCCLUDED:
                best = OCCLUDED
        return best

    def observed(self, x, y, now_s):
        return self.state(x, y, now_s) == VISIBLE

    def describe(self, now_s):
        return {"sources": [source.describe(now_s) for source in self.sources],
                "obstacles": [{"kind": o.label, "xy": [round(o.x, 3), round(o.y, 3)], "age_s": round(now_s - o.time_s, 3)}
                              for o in self.obstacles(now_s)]}

    def close(self):
        for source in self.sources:
            source.close()
