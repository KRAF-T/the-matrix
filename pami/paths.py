"""Prepared PAMI paths, written once in the TEAM frame (yellow = world, blue = world rotated by pi).

Each PAMI starts in one écurie and has one path per opponent douve.  Paths are polylines of waypoints; the
last waypoint lies inside the target douve.  Geometry was checked against the nominal scene (quarries,
borders) with the PAMI footprint (103 mm wide) and a >= 10 mm margin; it does NOT account for stones moved by
robots during the match, nor for robots: that is what the station checks before choosing.

Far écurie = world x > 0 (away from the audience), near écurie = audience side; the near paths are the far
paths mirrored about world x = 0 (the table is symmetric front/back).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from autonomy.field import opponent_douves, team_ecuries


@dataclass(frozen=True)
class PreparedPath:
    path_id: str            # "<ecurie>/<target>", e.g. "far/opp_far"
    ecurie: str             # "far" | "near"
    douve: str              # target opponent douve, team-relative: "opp_far" | "opp_centre" | "opp_near"
    waypoints: tuple        # ((x, y), ...) team frame, excluding the start pose
    cruise_m_s: float = 0.45

    def length_m(self, start_xy):
        points = (start_xy, *self.waypoints)
        return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


# Corridor between the quarry stones along the long edge (world x 0.865..0.975) and the castle walls: the PAMI
# leaves its écurie straight along x = 0.765, so its edge stays 48 mm from the stones and its 2-degree beam does not
# graze them (a start at the écurie centre, x = 0.85, is in line with the stone faces and stops on them).
_CORRIDOR_X = 0.765
_FAR = (
    ("opp_far", ((_CORRIDOR_X, -0.40), (0.60, -0.64))),
    ("opp_centre", ((_CORRIDOR_X, -0.22), (0.12, -0.44))),
    ("opp_near", ((_CORRIDOR_X, -0.24), (-0.30, -0.24), (-0.56, -0.64))),
)


def _mirror_name(douve):
    return {"opp_far": "opp_near", "opp_near": "opp_far"}.get(douve, douve)


def _build():
    paths = {}
    for douve, points in _FAR:
        paths[f"far/{douve}"] = PreparedPath(f"far/{douve}", "far", douve, points)
        mirrored = tuple((-x, y) for x, y in points)
        name = _mirror_name(douve)
        paths[f"near/{name}"] = PreparedPath(f"near/{name}", "near", name, mirrored)
    return paths


PATHS = _build()

# Start poses (team frame): on the corridor line (13.5 mm inside the écurie line), 20 mm from the table edge
# side, facing the castle (-y).
START_POSES = {"far": (_CORRIDOR_X, 1.42, -math.pi / 2), "near": (-_CORRIDOR_X, 1.42, -math.pi / 2)}


def opponent_douves_team_frame():
    """Opponent douves in the team frame, named by side: opp_far (x > 0), opp_centre, opp_near (x < 0).

    The team frame is a rotation of the world, so the same names hold for both teams; scoring uses the
    world-frame polygons of ``autonomy.field.opponent_douves``.
    """
    out = {}
    for zone in opponent_douves("yellow"):          # yellow team frame == world
        cx = zone.center[0]
        out["opp_far" if cx > 0.1 else "opp_near" if cx < -0.1 else "opp_centre"] = zone
    return out


def paths_for(ecurie: str):
    return [p for p in PATHS.values() if p.ecurie == ecurie]


def path_to_world(path: PreparedPath, team: str):
    """Waypoints of ``path`` in the world frame (for display and station checks)."""
    sign = 1.0 if team == "yellow" else -1.0
    return tuple((sign * x, sign * y) for x, y in path.waypoints)


def check_consistency():
    """Static sanity checks used by the tests: start poses inside their écurie, path ends inside a douve."""
    from autonomy.field import pami_footprint
    from autonomy.geometry import Pose2D, point_in_polygon
    ecuries = {e.name.removeprefix("ecurie_"): e for e in team_ecuries("yellow")}
    douves = opponent_douves_team_frame()
    problems = []
    for name, pose in START_POSES.items():
        if not ecuries[name].contains_points(pami_footprint(Pose2D(*pose))):
            problems.append(f"start {name} outside its écurie")
    for path in PATHS.values():
        if not point_in_polygon(*path.waypoints[-1], douves[path.douve].polygon):
            problems.append(f"{path.path_id} does not end inside {path.douve}")
    return problems
