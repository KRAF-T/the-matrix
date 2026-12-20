"""Choose one prepared path per PAMI from the obstacles the station believes in (world frame).

Score: first the number of DISTINCT opponent douves reached (5 points each, a second PAMI in the same douve
earns nothing), then the shortest total length.  A path is unusable when an obstacle's disc, inflated by the
PAMI half-width and a margin, intersects the polyline.  The PAMI never plans a detour: if every path of a PAMI
is blocked, it receives none (it stays in its écurie) unless ``allow_blocked`` is set.

Unknown is not free: each path is also sampled every ``step_m`` and checked against the station's coverage
(``state(x, y, now_s)``: visible / occluded / unknown, or the older ``observed(x, y, now_s)`` boolean).  Status of a
path, by precedence: ``blocked`` (an obstacle intersects it) > ``occluded`` (part of it is hidden right now behind a
detected object or a masked image area) > ``unknown`` (part of it is covered by no source) > ``free`` (entirely
visible and clear).  With ``unknown_policy="allow"`` (default) occluded and unknown paths stay usable but rank after
a free path for the same number of douves; with ``"avoid"`` they are not used.  Without coverage every path is
unknown.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

from pami.paths import START_POSES, paths_for

from .observations import Obstacle  # noqa: F401  (re-exported: the obstacle type of the world model)

PAMI_HALF_WIDTH_M = 0.0515


def _segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def world_polyline(path, team):
    sign = 1.0 if team == "yellow" else -1.0
    start = START_POSES[path.ecurie][:2]
    return [(sign * x, sign * y) for x, y in (start, *path.waypoints)]


def path_samples(path, team, step_m=0.05):
    """Points every ``step_m`` along the path (world frame), both ends included."""
    points = world_polyline(path, team)
    out = [points[0]]
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        n = max(1, math.ceil(math.dist((ax, ay), (bx, by)) / step_m))
        out.extend((ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(1, n + 1))
    return out


def unknown_fraction(path, team, observed, now_s, step_m=0.05):
    """Share of the path's samples that no source currently observes (1.0 without coverage)."""
    if observed is None:
        return 1.0
    samples = path_samples(path, team, step_m)
    return sum(1 for x, y in samples if not observed(x, y, now_s)) / len(samples)


def coverage_fractions(path, team, state, now_s, step_m=0.05):
    """(occluded share, unknown share) of the path's samples; ``state(x, y, now_s)`` -> visible/occluded/unknown."""
    if state is None:
        return 0.0, 1.0
    samples = path_samples(path, team, step_m)
    states = [state(x, y, now_s) for x, y in samples]
    return states.count("occluded") / len(samples), states.count("unknown") / len(samples)


def path_clearance(path, team, obstacles, margin_m=0.05):
    """Smallest free distance between the swept PAMI and any obstacle (negative = blocked), world frame."""
    points = world_polyline(path, team)
    best = math.inf
    for obstacle in obstacles:
        d = min(_segment_distance((obstacle.x, obstacle.y), points[i], points[i + 1]) for i in range(len(points) - 1))
        best = min(best, d - obstacle.radius_m - PAMI_HALF_WIDTH_M - margin_m)
    return best


@dataclass(frozen=True)
class Choice:
    assignment: dict          # pami id -> path id (absent: stay)
    distinct_douves: int
    total_length_m: float
    clearances: dict          # path id -> clearance (m)
    status: dict = None       # path id -> "blocked" | "occluded" | "unknown" | "free" (entirely visible)
    unknown: dict = None      # path id -> share of the path not visible (occluded or unknown)
    unknown_paths: int = 0    # chosen paths that are not entirely visible
    occluded: dict = None     # path id -> share of the path hidden right now


def choose(pamis, team, obstacles, margin_m=0.05, allow_blocked=False, observed=None, now_s=0.0,
           unknown_policy="allow", step_m=0.05, state=None):
    """``pamis``: {pami_id: ecurie}; ``state(x, y, now_s)`` (or ``observed``): station coverage (None: nothing seen).

    Returns the best ``Choice``: most distinct douves, then fewest paths not entirely visible, then shortest length.
    """
    if unknown_policy not in ("allow", "avoid"):
        raise ValueError("unknown_policy must be 'allow' or 'avoid'")
    if state is None and observed is not None:
        state = lambda x, y, t: "visible" if observed(x, y, t) else "unknown"  # noqa: E731
    clearances, options, status, unknown, occluded = {}, {}, {}, {}, {}
    for pami_id, ecurie in pamis.items():
        usable = []
        for path in paths_for(ecurie):
            clearance = path_clearance(path, team, obstacles, margin_m)
            clearances[path.path_id] = clearance
            hidden, uncovered = coverage_fractions(path, team, state, now_s, step_m)
            occluded[path.path_id] = hidden
            unknown[path.path_id] = hidden + uncovered
            status[path.path_id] = ("blocked" if clearance < 0 else "occluded" if hidden > 0
                                    else "unknown" if uncovered > 0 else "free")
            if clearance < 0 and not allow_blocked:
                continue
            if status[path.path_id] in ("occluded", "unknown") and unknown_policy == "avoid":
                continue
            usable.append(path)
        options[pami_id] = usable + [None]          # None: this PAMI stays home
    best, best_key = None, None
    ids = list(pamis)
    for combo in itertools.product(*(options[i] for i in ids)):
        chosen = [p for p in combo if p is not None]
        douves = {p.douve for p in chosen}
        length = sum(p.length_m(START_POSES[p.ecurie][:2]) for p in chosen)
        # A PAMI is only sent when it adds a douve: a second PAMI in the same douve scores nothing.
        if len(chosen) != len(douves):
            continue
        unknown_paths = sum(1 for p in chosen if unknown[p.path_id] > 0)
        key = (len(douves), -unknown_paths, -length)
        if best_key is None or key > best_key:
            best_key = key
            best = Choice({i: p.path_id for i, p in zip(ids, combo) if p is not None}, len(douves), length, clearances,
                          status, unknown, unknown_paths, occluded)
    return best
