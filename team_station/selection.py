"""Choose one prepared path per PAMI from the obstacles the station believes in (world frame).

Score: first the number of DISTINCT opponent douves reached (5 points each, a second PAMI in the same douve
earns nothing), then the shortest total length.  A path is unusable when an obstacle's disc, inflated by the
PAMI half-width and a margin, intersects the polyline.  The PAMI never plans a detour: if every path of a PAMI
is blocked, it receives none (it stays in its écurie) unless ``allow_blocked`` is set.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

from pami.paths import START_POSES, paths_for

PAMI_HALF_WIDTH_M = 0.0515


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    radius_m: float
    label: str = ""
    time_s: float = 0.0


def _segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def path_clearance(path, team, obstacles, margin_m=0.05):
    """Smallest free distance between the swept PAMI and any obstacle (negative = blocked), world frame."""
    sign = 1.0 if team == "yellow" else -1.0
    start = START_POSES[path.ecurie][:2]
    points = [(sign * x, sign * y) for x, y in (start, *path.waypoints)]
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


def choose(pamis, team, obstacles, margin_m=0.05, allow_blocked=False):
    """``pamis``: {pami_id: ecurie}.  Returns the best ``Choice``."""
    clearances, options = {}, {}
    for pami_id, ecurie in pamis.items():
        usable = []
        for path in paths_for(ecurie):
            clearance = path_clearance(path, team, obstacles, margin_m)
            clearances[path.path_id] = clearance
            if clearance >= 0 or allow_blocked:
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
        key = (len(douves), -length)
        if best_key is None or key > best_key:
            best_key = key
            best = Choice({i: p.path_id for i, p in zip(ids, combo) if p is not None}, len(douves), length, clearances)
    return best
