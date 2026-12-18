"""LiDAR obstacle perception and motion-dependent stopping zones.

Scan contract: ``angle_i = angle_min + i * angle_increment`` in the lidar frame
(robot_base axes, +X forward, counter-clockwise positive); the simulator reports a
negative increment (clockwise LD06 rotation).  Distance 0 / ``valid_points`` false
means no return.  Each point carries its own time offset; points are transformed
with the estimated pose at their own acquisition time.

Visibility limits (documented, not hidden): the beam is 0.39 m above the table, so
70 mm borders and 330 mm stone stacks are below it; only masts, people and other
tall objects are observed.  Points outside the known table (fixed beacon masts,
audience) are discarded using the static field map.  The robot's own mast is not
modelled as an obstruction in the simulator; ``blind_sectors_rad`` and the
``self_radius_m`` filter suppress returns from the robot itself.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from .field import inside_table


@dataclass
class LidarConfig:
    self_radius_m: float = 0.20          # ignore returns closer than this (own structure)
    table_margin_m: float = 0.03         # discard points within this distance of the borders
    cluster_gap_m: float = 0.06
    min_cluster_points: int = 2
    confirm_scans: int = 2               # an obstacle must persist to trigger a stop
    association_m: float = 0.15
    forget_scans: int = 3
    blind_sectors_rad: list = field(default_factory=list)
    # Stopping zone: footprint + margin + v*reaction + v^2/(2*decel)
    half_width_m: float = 0.18
    front_m: float = 0.29
    rear_m: float = 0.15
    margin_m: float = 0.08
    reaction_s: float = 0.35
    decel_m_s2: float = 0.8
    min_lookahead_m: float = 0.10
    # A mast seen at 0.39 m says little about the rest of an opponent's body: by the
    # rules a robot's perimeter is <= 1200 mm, so assume up to 0.15 m around a cluster.
    obstacle_inflation_m: float = 0.15
    # Robot-frame box occupied by the robot itself, its gripper and a carried stone
    # (x_min, x_max, y_min, y_max).  Returns inside it cannot be another robot.
    self_box: tuple = (-0.17, 0.42, -0.20, 0.20)


@dataclass
class Obstacle:
    track_id: int
    x: float
    y: float
    radius: float
    points: int
    seen: int
    missed: int = 0
    first_time: float = 0.0
    last_time: float = 0.0

    @property
    def confirmed(self):
        return self.seen >= 1

    def to_dict(self):
        return {"id": self.track_id, "x": self.x, "y": self.y, "r": self.radius, "n": self.points,
                "seen": self.seen, "missed": self.missed}


class LidarPerception:
    def __init__(self, config: LidarConfig | None = None):
        self.cfg = config or LidarConfig()
        self.tracks: list[Obstacle] = []
        self._next_id = 0
        self.scans = 0
        self.process_s = 0.0
        self.last_points_world = np.zeros((0, 2))
        self.last_scan_time = None
        self.last_sequence = None
        self.gaps = 0

    def scan_points(self, scan, pose_at):
        """Valid points of one scan, in robot frame and world frame (per-point pose)."""
        d = np.asarray(scan.distances_m, dtype=np.float64)
        n = len(d)
        valid = np.asarray(scan.valid_points, dtype=bool) if len(scan.valid_points) == n else d > 0
        valid &= (d >= max(scan.min_range_m, self.cfg.self_radius_m)) & (d <= scan.max_range_m) & np.isfinite(d)
        ang = scan.angle_min_rad + np.arange(n) * scan.angle_increment_rad
        for a0, a1 in self.cfg.blind_sectors_rad:
            span = (a1 - a0) % (2 * math.pi)
            valid &= ((-ang - a0) % (2 * math.pi)) > span  # sectors use the clockwise convention
        offsets = np.asarray(scan.point_time_offsets_s, dtype=np.float64) if len(scan.point_time_offsets_s) == n else np.zeros(n)
        lx_all, ly_all = d * np.cos(ang), d * np.sin(ang)
        bx0, bx1, by0, by1 = self.cfg.self_box
        valid &= ~((lx_all >= bx0) & (lx_all <= bx1) & (ly_all >= by0) & (ly_all <= by1))
        idx = np.nonzero(valid)[0]
        local = np.stack([lx_all[idx], ly_all[idx]], axis=1)
        world = np.zeros_like(local)
        # Group by unique timestamps (physics-step batches) to limit pose queries.
        times = scan.start_time_s + offsets[idx]
        for t in np.unique(np.round(times, 4)):
            sel = np.abs(times - t) < 5e-5
            p = pose_at(float(t))
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            lx, ly = local[sel, 0], local[sel, 1]
            world[sel, 0] = p.x + c * lx - s * ly
            world[sel, 1] = p.y + s * lx + c * ly
        return local, world, idx

    def process(self, scan, pose_at):
        t0 = time.perf_counter()
        seq = scan.metadata.sequence
        if self.last_sequence is not None and seq != self.last_sequence + 1:
            self.gaps += 1
        self.last_sequence = seq
        local, world, idx = self.scan_points(scan, pose_at)
        keep = np.array([inside_table(x, y, self.cfg.table_margin_m) for x, y in world], dtype=bool) if len(world) else np.zeros(0, bool)
        world, idx = world[keep], idx[keep]
        self.last_points_world = world
        clusters = self._cluster(world, idx)
        self._track(clusters, scan.end_time_s)
        self.scans += 1
        self.last_scan_time = scan.end_time_s
        self.process_s += time.perf_counter() - t0
        return clusters

    def _cluster(self, world, idx):
        clusters = []
        if len(world) == 0:
            return clusters
        current = [0]
        for k in range(1, len(world)):
            adjacent = idx[k] - idx[k - 1] <= 3
            if adjacent and np.linalg.norm(world[k] - world[k - 1]) < self.cfg.cluster_gap_m:
                current.append(k)
            else:
                clusters.append(current)
                current = [k]
        clusters.append(current)
        # Wrap-around merge.
        if len(clusters) > 1 and np.linalg.norm(world[clusters[0][0]] - world[clusters[-1][-1]]) < self.cfg.cluster_gap_m:
            clusters[0] = clusters.pop() + clusters[0]
        out = []
        for c in clusters:
            if len(c) < self.cfg.min_cluster_points:
                continue
            pts = world[c]
            centre = pts.mean(axis=0)
            out.append((float(centre[0]), float(centre[1]), float(np.max(np.linalg.norm(pts - centre, axis=1)) + 0.02), len(c)))
        return out

    def _track(self, clusters, t):
        used = set()
        for tr in self.tracks:
            best, bd = None, self.cfg.association_m
            for k, (x, y, r, n) in enumerate(clusters):
                if k in used:
                    continue
                dd = math.hypot(x - tr.x, y - tr.y)
                if dd < bd:
                    best, bd = k, dd
            if best is None:
                tr.missed += 1
            else:
                used.add(best)
                tr.x, tr.y, tr.radius, tr.points = clusters[best]
                tr.seen += 1
                tr.missed = 0
                tr.last_time = t
        for k, (x, y, r, n) in enumerate(clusters):
            if k not in used:
                self.tracks.append(Obstacle(self._next_id, x, y, r, n, 1, 0, t, t))
                self._next_id += 1
        self.tracks = [tr for tr in self.tracks if tr.missed < self.cfg.forget_scans]

    def confirmed(self):
        return [tr for tr in self.tracks if tr.seen >= self.cfg.confirm_scans and tr.missed == 0]

    def stopping_zone(self, pose, vx, vy):
        """Robot-frame rectangle swept by the commanded/estimated motion."""
        cfg = self.cfg
        speed = math.hypot(vx, vy)
        look = max(cfg.min_lookahead_m, speed * cfg.reaction_s + speed * speed / (2 * cfg.decel_m_s2)) + cfg.margin_m
        x0, x1 = -cfg.rear_m - cfg.margin_m, cfg.front_m + cfg.margin_m
        y0, y1 = -cfg.half_width_m - cfg.margin_m, cfg.half_width_m + cfg.margin_m
        if speed > 1e-3:
            ux, uy = vx / speed, vy / speed
            x0, x1 = min(x0, x0 + ux * look), max(x1, x1 + ux * look)
            y0, y1 = min(y0, y0 + uy * look), max(y1, y1 + uy * look)
        return x0, x1, y0, y1

    def blocking(self, pose, vx, vy, wz=0.0, confirmed_only=True):
        """Confirmed obstacles intersecting the stopping zone (robot frame test).

        Rotation sweeps a disc of the footprint's circumscribed radius.
        """
        x0, x1, y0, y1 = self.stopping_zone(pose, vx, vy)
        sweep = math.hypot(self.cfg.front_m, self.cfg.half_width_m) + self.cfg.margin_m if abs(wz) > 0.05 else 0.0
        hits = []
        for tr in (self.confirmed() if confirmed_only else self.tracks):
            lx, ly = pose.to_local(tr.x, tr.y)
            r = tr.radius + self.cfg.obstacle_inflation_m
            inside_rect = x0 - r <= lx <= x1 + r and y0 - r <= ly <= y1 + r
            if inside_rect or math.hypot(lx, ly) < sweep + r:
                hits.append((tr, lx, ly))
        return hits
