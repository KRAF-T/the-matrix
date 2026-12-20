"""Static Eurobot 2027 field map, expressed in the repository ``world`` frame.

``world`` is the right-handed standard frame defined in docs/sensor-foundations.md:
Godot (x, y, z) maps to world (-z, -x, y).  On the table this means:

* world +X points away from the public (Godot -Z), world +Y towards the yellow side
  (Godot -X), +Z up; yaw is measured about +Z, counter-clockwise.
* The official SVG plan (3000 x 2000 mm, origin top-left, y downwards, audience view)
  maps to world as ``x = 1.0 - svg_y/1000``, ``y = 1.5 - svg_x/1000``.

Everything here is a legitimate a-priori input: official dimensions, zone layout
read from ``docs/official/Eurobot-2027/playmat/table.svg`` (layer ``dépose`` for
construction zones, ``Zone_jaune`` for the throne room), the nominal quarry layout
from rules figure 8 (as approximated by the simulator scene), and the known
initial robot pose.  Nothing here is read from the simulator at runtime.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Pose2D, circle_polygon, polygon_inside, polygons_overlap, rect_polygon

TABLE_X = (-1.0, 1.0)      # world x extent of the playing surface (2 m)
TABLE_Y = (-1.5, 1.5)      # world y extent (3 m)
STONE_LENGTH, STONE_WIDTH, STONE_HEIGHT = 0.320, 0.110, 0.110
STONE_LEVEL_CENTER_Z = (0.055, 0.165, 0.275)


def svg_to_world(sx_mm: float, sy_mm: float) -> tuple[float, float]:
    return 1.0 - sy_mm / 1000.0, 1.5 - sx_mm / 1000.0


def godot_to_world_xy(gx: float, gz: float) -> tuple[float, float]:
    return -gz, -gx


@dataclass(frozen=True)
class Zone:
    name: str
    kind: str            # "wall", "tower", "throne"
    polygon: tuple
    center: tuple

    def overlaps(self, footprint) -> bool:
        return polygons_overlap(footprint, self.polygon)

    def contains(self, footprint) -> bool:
        return polygon_inside(footprint, self.polygon)


def _wall(name, cx, cy, yaw):
    return Zone(name, "wall", tuple(rect_polygon(cx, cy, 0.400, 0.200, yaw)), (cx, cy))


def _tower(name, cx, cy):
    return Zone(name, "tower", tuple(circle_polygon(cx, cy, 0.100)), (cx, cy))


# Yellow construction zones (world y > 0).  Official zones are 200 x 400 mm walls and
# 200 mm diameter towers; the boundary line belongs to the zone.
YELLOW_CONSTRUCTION_ZONES = (
    _wall("wall_centre", 0.0, 0.65, 0.0),
    _wall("wall_back", 0.60, 1.25, math.pi / 2),
    _wall("wall_front", -0.60, 1.25, math.pi / 2),
    _wall("wall_diag_back", 0.4292, 0.8207, math.pi / 4),
    _wall("wall_diag_front", -0.4293, 0.8207, -math.pi / 4),
    _tower("tower_back_outer", 0.60, 1.00),
    _tower("tower_back_inner", 0.25, 0.65),
    _tower("tower_front_outer", -0.60, 1.00),
    _tower("tower_front_inner", -0.25, 0.65),
)

# Throne room (start and arrival area): 500 x 500 mm against the yellow short side.
# SVG Zone_jaune: x 4..495 mm, y 756..1244 mm.  The coloured line and the table
# border are included in the zone.
YELLOW_THRONE_ROOM = Zone("throne_yellow", "throne",
                          tuple(rect_polygon(0.0, 1.25, 0.500, 0.500, 0.0)), (0.0, 1.25))

# Known initial pose (simulator match placement, Godot (-1.16, 0, 0), yaw pi/2).
YELLOW_START_POSE = Pose2D(0.0, 1.16, math.pi / 2)


@dataclass(frozen=True)
class Quarry:
    name: str
    center: tuple        # nominal world (x, y)
    long_axis_yaw: float  # world yaw of the stones' 320 mm axis


def _quarry(name, gx, gz, godot_heading):
    x, y = godot_to_world_xy(gx, gz)
    # Godot local +X (stone long axis) rotated by heading about +Y, mapped to world.
    lx, lz = math.cos(godot_heading), -math.sin(godot_heading)
    return Quarry(name, (x, y), math.atan2(-lx, -lz))


# Nominal quarry layout (rules figure 8 grid, as placed in the simulated scene).
QUARRIES = tuple([_quarry(f"q_center_{'front' if s > 0 else 'back'}", 0.0, s * 0.50, math.pi / 2) for s in (1.0, -1.0)]
                 + [_quarry(f"q_{x:+.3f}_{'front' if s > 0 else 'back'}", x, s * 0.92, 0.0)
                    for s in (1.0, -1.0) for x in (-1.08, -0.465, 0.465, 1.08)])


def quarry(name: str) -> Quarry:
    for q in QUARRIES:
        if q.name == name:
            return q
    raise KeyError(name)


# Robot footprint in robot_base (x forward, y left), including the open gripper
# jaws: chassis 300 x 280 mm, jaws reaching 0.29 m forward and +/-0.178 m laterally.
ROBOT_FOOTPRINT_LOCAL = ((0.29, 0.178), (-0.15, 0.178), (-0.15, -0.178), (0.29, -0.178))
ROBOT_CHASSIS_HALF = (0.15, 0.14)
GRIPPER_REACH_M = 0.25     # nominal stone centre ahead of robot_base when grasped


def robot_footprint(pose: Pose2D):
    return [pose.compose(x, y) for x, y in ROBOT_FOOTPRINT_LOCAL]


def stone_footprint(cx, cy, long_axis_yaw):
    return rect_polygon(cx, cy, STONE_LENGTH, STONE_WIDTH, long_axis_yaw)


def inside_table(x: float, y: float, margin: float = 0.0) -> bool:
    return TABLE_X[0] + margin <= x <= TABLE_X[1] - margin and TABLE_Y[0] + margin <= y <= TABLE_Y[1] - margin


# Fixed vertical supports outside the playing area that intersect the LiDAR plane.
# In the simulated venue these are the camera beacon stands (``arena.gd``
# build_cameras: Godot box 45 x 43 mm at (0.11, -1.17) and 38 x 40 mm at
# (1.65, 0.72)).  On a real table they would be the organiser's fixed beacon
# supports, surveyed once.  (name, world x, world y, half extent along world x,
# half extent along world y); the boxes are axis-aligned.
LIDAR_LANDMARKS = (("central_mast", 1.17, -0.11, 0.0215, 0.0225), ("lateral_mast", -0.72, -1.65, 0.020, 0.019))


def team_landmarks(team: str):
    """Fixed LiDAR landmarks expressed in the team frame.

    The team frame is the world frame for yellow and the world frame rotated by
    pi about +Z for blue (``match_sdk.frames``).  All strategy geometry (start
    pose, construction zones, quarry names) is written once in the team frame,
    so only inputs that are fixed in the *world* need converting.
    """
    from match_sdk.frames import team_to_world
    out = []
    for name, x, y, hx, hy in LIDAR_LANDMARKS:
        tx, ty, _ = team_to_world((x, y, 0.0), team)   # the rotation by pi is its own inverse
        out.append((name, tx, ty, hx, hy))              # half extents are unchanged by a pi rotation
    return tuple(out)


# ---------------------------------------------------------------------------- PAMI (E.4)
# Read from docs/official/Eurobot-2027/playmat/table.svg, layer ``PAMI``: écuries are the
# ``zone_depart_jaune`` / ``zone_depart_bleu`` rectangles (290 x 190 mm drawn with a 10 mm line, so
# 300 x 200 mm outer, against the table corner); douves are the six navy (#000080) rectangles
# (390 x 190 mm drawn, 400 x 200 mm outer).  Lines belong to the zones, hence the outer size.
# Yellow frame = world.  Blue objects are the yellow ones rotated by pi about +Z.

@dataclass(frozen=True)
class AxisRect:
    """Axis-aligned world rectangle (x_min, x_max, y_min, y_max), boundary included."""
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def center(self):
        return ((self.x_min + self.x_max) / 2, (self.y_min + self.y_max) / 2)

    def polygon(self):
        return ((self.x_min, self.y_min), (self.x_max, self.y_min), (self.x_max, self.y_max), (self.x_min, self.y_max))

    def contains_points(self, points, tolerance=1e-9) -> bool:
        return all(self.x_min - tolerance <= x <= self.x_max + tolerance and
                   self.y_min - tolerance <= y <= self.y_max + tolerance for x, y in points)


# SVG x 0..200, y 0..300 (far corner) and y 1700..2000 (audience corner), yellow side.
YELLOW_ECURIES = (
    AxisRect("ecurie_far", 0.70, 1.00, 1.30, 1.50),
    AxisRect("ecurie_near", -1.00, -0.70, 1.30, 1.50),
)


def _douve(name, cx, cy, axis_yaw):
    return Zone(name, "douve", tuple(rect_polygon(cx, cy, 0.400, 0.200, axis_yaw)), (cx, cy))


# Douves of the YELLOW castle (world y > 0).  Yellow PAMIs score in the BLUE douves (opponent_douves).
YELLOW_DOUVES = (
    _douve("douve_centre", 0.0, 0.4497, 0.0),
    _douve("douve_back", 0.5707, 0.6793, math.pi / 4),
    _douve("douve_front", -0.5707, 0.6793, -math.pi / 4),
)


def team_douves(team: str):
    """Douves of ``team``'s castle, world frame."""
    if team == "yellow":
        return YELLOW_DOUVES
    if team != "blue":
        raise ValueError("team must be yellow or blue")
    return tuple(Zone(z.name, z.kind, tuple((-x, -y) for x, y in z.polygon), (-z.center[0], -z.center[1]))
                 for z in YELLOW_DOUVES)


def opponent_douves(team: str):
    """Douves a PAMI of ``team`` must reach (the opponent castle), world frame."""
    return team_douves("blue" if team == "yellow" else "yellow")


def team_ecuries(team: str):
    if team == "yellow":
        return YELLOW_ECURIES
    if team != "blue":
        raise ValueError("team must be yellow or blue")
    return tuple(AxisRect(e.name, -e.x_max, -e.x_min, -e.y_max, -e.y_min) for e in YELLOW_ECURIES)


# PAMI douve V1 collision footprint in its own frame (x forward, y left), origin = wheel axle midpoint:
# 96 x 103 mm rectangle centred 10 mm ahead of the axle (PAMI-DOUVE-V1/simulation_pami_v1.json).
PAMI_FOOTPRINT_LOCAL = ((0.058, 0.0515), (-0.038, 0.0515), (-0.038, -0.0515), (0.058, -0.0515))


def pami_footprint(pose: Pose2D):
    return [pose.compose(x, y) for x, y in PAMI_FOOTPRINT_LOCAL]
