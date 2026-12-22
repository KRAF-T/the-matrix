"""PAMI corridors in the team frame, and the rule "the main robot is out of their way before they leave".

A PAMI leaves its écurie at 85 s (rule E.4; ours waits for 85.25 s on board) and follows one of three prepared
paths (``pami.paths``) that all start with the same straight run along the table edge.  The station refuses to send a
PAMI whose path comes within ``robot disc + PAMI half-width + margin`` of an obstacle (``team_station.selection``).
The main robot must therefore leave every corridor *before* the station's last decision (85 s), by a margin, and
must not be asked to be anywhere else than where the PAMIs will have gone by then.

Same numbers as the station on purpose: a corridor the robot considers clear is a corridor the station considers
clear, so the two programs never disagree about the robot (``CLEAR_RADIUS_M``).  Everything is in the team frame
(yellow = world; the blue program plays the same code in its own frame).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from pami.paths import PATHS, START_POSES

PAMI_HALF_WIDTH_M = 0.0515        # team_station.selection.PAMI_HALF_WIDTH_M
STATION_MARGIN_M = 0.05           # team_station.selection.choose(margin_m)
ROBOT_DISC_M = 0.21               # team_station.observations.DEFAULT_RADIUS_M["own_robot"]
PAMI_RELEASE_S = 85.0             # rule: a PAMI leaving before is withdrawn
PAMI_DEPART_ONBOARD_S = 85.25     # pami.controller
STATION_LAST_DECISION_S = 85.0    # team_station.main --final-decision


def _segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


@dataclass(frozen=True)
class CorridorConfig:
    extra_margin_m: float = 0.04          # on top of the station's own criterion (localisation error, control error)
    clear_margin_s: float = 1.0           # the robot should be out this long before the station's last decision
    latest_clear_s: float = 88.5          # a PAMI that waits for the way to clear still reaches the farthest douve (7.2 s at
                                          # 0.45 m/s from 85.25 s) with 3 s to spare: later than this the points are lost
    shared_prefix_m: float = 1.6          # where the prepared paths diverge: the common run (first 1.6 m)


class PamiCorridors:
    """Corridor geometry for one team frame; ``name`` is ``"far"`` or ``"near"`` (the écurie it leaves)."""

    def __init__(self, config: CorridorConfig | None = None):
        self.cfg = config or CorridorConfig()
        self.clear_radius_m = ROBOT_DISC_M + PAMI_HALF_WIDTH_M + STATION_MARGIN_M + self.cfg.extra_margin_m
        self.polylines = {}
        for ecurie in ("far", "near"):
            start = START_POSES[ecurie][:2]
            self.polylines[ecurie] = [(start, *p.waypoints) for p in PATHS.values() if p.ecurie == ecurie]

    @property
    def clear_by_s(self):
        """Match time by which the robot must be outside every corridor."""
        return STATION_LAST_DECISION_S - self.cfg.clear_margin_s

    @property
    def latest_clear_s(self):
        return self.cfg.latest_clear_s

    def distance(self, name, x, y):
        """Distance from a point to the nearest prepared path of the corridor."""
        best = math.inf
        for poly in self.polylines[name]:
            for i in range(len(poly) - 1):
                best = min(best, _segment_distance((x, y), poly[i], poly[i + 1]))
        return best

    def blocked_by(self, x, y, margin_m=0.0):
        """Corridors the robot centre at (x, y) blocks (empty set: clear)."""
        return {n for n in self.polylines if self.distance(n, x, y) < self.clear_radius_m + margin_m}

    def exposure(self, poses, margin_m=0.0):
        """Corridors touched by any of the poses (objects with ``x``, ``y`` or (x, y) tuples)."""
        out = set()
        for p in poses:
            x, y = (p.x, p.y) if hasattr(p, "x") else (p[0], p[1])
            out |= self.blocked_by(x, y, margin_m)
        return out

    def exposure_along(self, start, end, step_m=0.1, margin_m=0.0):
        """Corridors crossed by the straight leg start -> end."""
        n = max(1, math.ceil(math.dist(start, end) / step_m))
        return self.exposure([(start[0] + (end[0] - start[0]) * i / n, start[1] + (end[1] - start[1]) * i / n)
                              for i in range(n + 1)], margin_m)

    def nearest_clear_point(self, x, y, avoid=("far", "near"), search_m=1.2, step_m=0.05):
        """Closest point to (x, y) outside the given corridors (a direction to leave to), or None."""
        if not any(self.distance(n, x, y) < self.clear_radius_m for n in avoid):
            return (x, y)
        best = None
        for k in range(1, int(search_m / step_m) + 1):
            r = k * step_m
            for a in range(36):
                ang = 2 * math.pi * a / 36
                px, py = x + r * math.cos(ang), y + r * math.sin(ang)
                if abs(px) > 0.95 or abs(py) > 1.45:
                    continue
                if all(self.distance(n, px, py) >= self.clear_radius_m for n in avoid):
                    return (px, py)
        return best
