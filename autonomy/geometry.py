"""Small planar geometry helpers.  Poses are (x, y, yaw) in metres/radians."""
from __future__ import annotations

import math
from dataclasses import dataclass


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def compose(self, local_x: float, local_y: float) -> tuple[float, float]:
        """Point in this pose's local frame -> parent frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * local_x - s * local_y, self.y + s * local_x + c * local_y

    def to_local(self, x: float, y: float) -> tuple[float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def as_list(self):
        return [self.x, self.y, self.yaw]


def rect_polygon(cx, cy, length, width, yaw):
    """Corners of a rectangle centred at (cx, cy) with its length along yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for lx, ly in ((length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2), (length / 2, -width / 2)):
        out.append((cx + c * lx - s * ly, cy + s * lx + c * ly))
    return out


def point_in_polygon(x, y, polygon) -> bool:
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            t = (y - y1) / (y2 - y1)
            if x < x1 + t * (x2 - x1):
                inside = not inside
    return inside


def _segments_intersect(a, b, c, d) -> bool:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def polygons_overlap(p, q) -> bool:
    """True when two simple polygons share any area or boundary crossing."""
    if any(point_in_polygon(x, y, q) for x, y in p) or any(point_in_polygon(x, y, p) for x, y in q):
        return True
    for i in range(len(p)):
        for j in range(len(q)):
            if _segments_intersect(p[i], p[(i + 1) % len(p)], q[j], q[(j + 1) % len(q)]):
                return True
    return False


def polygon_inside(inner, outer) -> bool:
    return all(point_in_polygon(x, y, outer) for x, y in inner)


def circle_polygon(cx, cy, r, n=32):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
