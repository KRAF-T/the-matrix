"""Evaluation-only: official-rule score of each robot from the final ground-truth snapshot.

Implements the rules the simulator can represent (stones, walls, return to the throne room, and PAMI douves when
the PAMI fleet is enabled).  Graal, PAMI attacks, bombardment and vertical constructions (towers, door) are not
modelled by the simulator and score 0 here.
Never imported by runtime controller modules.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

from .field import (STONE_LEVEL_CENTER_Z, YELLOW_CONSTRUCTION_ZONES, YELLOW_THRONE_ROOM, opponent_douves,
                    pami_footprint, robot_footprint, stone_footprint)
from .geometry import Pose2D


def _to_team_frame(final, team):
    """Ground truth is in the world frame; the blue team frame is the world rotated by pi about Z."""
    if team == "yellow":
        return final
    rot = lambda p: [-p[0], -p[1], p[2] + math.pi]
    return {**final, "robot": rot(final["opponent"]),
            "stones": [{**s, "x": -s["x"], "y": -s["y"], "long_axis_yaw": s["long_axis_yaw"] + math.pi} for s in final["stones"]]}


def score_both(final):
    """Scores of both teams (two-robot match).  Stones are scored in the zones of the team they lie in."""
    return {team: score_final(final, team) for team in ("yellow", "blue")}


def score_final(final, team="yellow"):
    """``final`` is one ground-truth row (``world_truth``); ``team`` selects whose zones and throne room count."""
    final = _to_team_frame(final, team)
    zones = {z.name: [] for z in YELLOW_CONSTRUCTION_ZONES}
    for i, s in enumerate(final["stones"]):
        if abs(s["tilt"][0]) > 0.3 or abs(s["tilt"][1]) > 0.3:      # not lying flat
            continue
        fp = stone_footprint(s["x"], s["y"], s["long_axis_yaw"])
        hits = [z for z in YELLOW_CONSTRUCTION_ZONES if z.overlaps(fp)]
        if not hits:
            continue
        z = min(hits, key=lambda z: math.hypot(z.center[0] - s["x"], z.center[1] - s["y"]))
        zones[z.name].append({"index": i, "z": s["z"], "x": s["x"], "y": s["y"]})
    detail, stones, walls = {}, 0, 0
    for z in YELLOW_CONSTRUCTION_ZONES:
        members = zones[z.name]
        stones += len(members)
        levels = {min(range(3), key=lambda k: abs(m["z"] - STONE_LEVEL_CENTER_Z[k])) for m in members
                  if min(abs(m["z"] - c) for c in STONE_LEVEL_CENTER_Z) < 0.04}
        wall = z.kind == "wall" and levels == {0, 1, 2}
        walls += int(wall)
        if members:
            detail[z.name] = {"stones": len(members), "levels": sorted(levels), "wall": wall,
                              "z": [round(m["z"], 3) for m in members]}
    fp = robot_footprint(Pose2D(*final["robot"]))
    arrival = 10 if YELLOW_THRONE_ROOM.contains(fp) else 5 if YELLOW_THRONE_ROOM.overlaps(fp) else 0
    return {"stones_in_zones": stones, "walls": walls, "arrival": arrival, "zones": detail,
            "total": stones + 5 * walls + arrival, "t": final["t"]}


def score_pamis(pamis, team):
    """E.4: 5 points per DISTINCT opponent douve where any part of a team PAMI's vertical projection lies at the
    end; a PAMI removed for leaving its écurie before 85 s does not count.  ``pamis`` is the simulator truth list
    (``pose_world`` = [x, y, yaw] of the wheel-axle midpoint, world frame)."""
    douves = opponent_douves(team)
    occupied, units = set(), {}
    for pami in pamis:
        if pami.get("team") != team:
            continue
        if pami.get("removed"):
            units[pami["id"]] = "removed"
            continue
        footprint = pami_footprint(Pose2D(*pami["pose_world"]))
        hits = sorted(z.name for z in douves if z.overlaps(footprint))
        units[pami["id"]] = {"douves": hits, "pose_world": [round(v, 3) for v in pami["pose_world"]]}
        occupied.update(hits)
    return {"douves": sorted(occupied), "points": 5 * len(occupied), "units": units}


def score_run(run_dir, both=False):
    path = Path(run_dir) / "evaluation" / "ground_truth.jsonl"
    rows = [json.loads(l) for l in open(path) if l.strip()]
    return score_both(rows[-1]) if both else score_final(rows[-1])


if __name__ == "__main__":
    print(json.dumps(score_run(sys.argv[1], both="--both" in sys.argv), indent=1))
