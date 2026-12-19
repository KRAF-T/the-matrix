"""Static + dynamic obstacle avoidance on the table: grid A* with visibility smoothing.

Everything is expressed in the team frame.  Obstacles are the a-priori map (quarry stacks,
stones the robot has itself placed) and LiDAR tracks supplied by the caller.  The robot is
modelled as a disc: ``radius`` is the clearance kept from every obstacle and from the borders.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

TABLE_X = (-1.0, 1.0)
TABLE_Y = (-1.5, 1.5)


@dataclass(frozen=True)
class Rect:
    cx: float
    cy: float
    length: float
    width: float
    yaw: float


@dataclass(frozen=True)
class Disc:
    cx: float
    cy: float
    r: float


def _distance_field(X, Y, obstacles):
    d = np.full(X.shape, 1e9)
    for o in obstacles:
        if isinstance(o, Disc):
            d = np.minimum(d, np.hypot(X - o.cx, Y - o.cy) - o.r)
        else:
            c, s = math.cos(o.yaw), math.sin(o.yaw)
            lx = c * (X - o.cx) + s * (Y - o.cy)
            ly = -s * (X - o.cx) + c * (Y - o.cy)
            d = np.minimum(d, np.hypot(np.maximum(np.abs(lx) - o.length / 2, 0.0),
                                       np.maximum(np.abs(ly) - o.width / 2, 0.0)))
    return d


class GridPlanner:
    def __init__(self, res=0.02):
        self.res = res
        self.xs = np.arange(TABLE_X[0], TABLE_X[1] + 1e-9, res)
        self.ys = np.arange(TABLE_Y[0], TABLE_Y[1] + 1e-9, res)
        self.X, self.Y = np.meshgrid(self.xs, self.ys, indexing="ij")

    def blocked_mask(self, obstacles, radius, border_margin=None):
        bm = radius if border_margin is None else border_margin
        mask = _distance_field(self.X, self.Y, obstacles) < radius
        mask |= (self.X < TABLE_X[0] + bm) | (self.X > TABLE_X[1] - bm)
        mask |= (self.Y < TABLE_Y[0] + bm) | (self.Y > TABLE_Y[1] - bm)
        return mask

    def _idx(self, x, y):
        i = int(round((x - TABLE_X[0]) / self.res))
        j = int(round((y - TABLE_Y[0]) / self.res))
        return min(max(i, 0), len(self.xs) - 1), min(max(j, 0), len(self.ys) - 1)

    def _free_segment(self, mask, a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)))
        for k in range(n + 1):
            t = k / n
            i, j = self._idx(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            if mask[i, j]:
                return False
        return True

    def plan(self, start, goal, obstacles, radius=0.22, border_margin=0.17, clear_radius=0.20):
        """Waypoints from ``start`` to ``goal`` (both (x, y)); the last is ``goal``.  None if no path.

        Cells within ``clear_radius`` of the start or the goal are always free, so a robot that begins
        (or ends) next to a stack can still leave (or arrive).
        """
        mask = self.blocked_mask(obstacles, radius, border_margin)
        for p in (start, goal):
            mask &= np.hypot(self.X - p[0], self.Y - p[1]) > clear_radius
        s, g = self._idx(*start), self._idx(*goal)
        if s == g or self._free_segment(mask, start, goal):
            return [tuple(goal)]
        open_ = [(0.0, s)]
        cost = {s: 0.0}
        parent = {}
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        nx, ny = mask.shape
        while open_:
            _, cur = heapq.heappop(open_)
            if cur == g:
                break
            for di, dj, w in steps:
                nb = (cur[0] + di, cur[1] + dj)
                if not (0 <= nb[0] < nx and 0 <= nb[1] < ny) or mask[nb]:
                    continue
                c = cost[cur] + w
                if c < cost.get(nb, 1e18):
                    cost[nb] = c
                    parent[nb] = cur
                    h = math.hypot(nb[0] - g[0], nb[1] - g[1])
                    heapq.heappush(open_, (c + h, nb))
        if g not in parent and g != s:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(parent[cells[-1]])
        cells.reverse()
        pts = [(self.xs[i], self.ys[j]) for i, j in cells]
        pts[0] = tuple(start)
        pts[-1] = tuple(goal)
        out = [pts[0]]
        k = 0
        while k < len(pts) - 1:       # greedy line-of-sight smoothing
            nxt = len(pts) - 1
            while nxt > k + 1 and not self._free_segment(mask, pts[k], pts[nxt]):
                nxt -= 1
            out.append(pts[nxt])
            k = nxt
        return [(float(x), float(y)) for x, y in out[1:]]


def path_length(start, pts):
    total, prev = 0.0, start
    for p in pts:
        total += math.hypot(p[0] - prev[0], p[1] - prev[1])
        prev = p
    return total
