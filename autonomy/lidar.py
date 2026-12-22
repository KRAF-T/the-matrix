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
    # Stopping zone shape.  False: the reference test (axis-aligned box of the swept footprint, obstacle radius added as a square).
    # True: the footprint swept along the motion with the obstacle radius as a disc (rounded corners), and a look-ahead computed
    # from the speed the bridge can deliver rather than the raw command.  Both keep every obstacle ahead blocking.
    swept_zone: bool = False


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
        self.outside_points_world = np.zeros((0, 2))
        self.outside_clusters = []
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
        # Points outside the table are not obstacles, but compact clusters there may be
        # known fixed landmarks (used for absolute correction by the controller).
        self.outside_clusters = self._cluster(world[~keep], idx[~keep]) if len(world) else []
        self.outside_points_world = world[~keep]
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

    def swept_gap(self, lx, ly, vx, vy, max_speed=None):
        """Distance from a point (robot frame) to the area the footprint (plus margin) sweeps along the motion over the
        stopping look-ahead: the convex hull of the footprint and the footprint moved by ``look`` along the velocity.

        ``max_speed`` caps the speed used for the look-ahead: the bridge saturates a command beyond it, so the robot
        cannot be going faster than that and the stopping distance must not be computed from the unsaturated command.
        """
        cfg = self.cfg
        speed = math.hypot(vx, vy)
        if max_speed is not None:
            speed = min(speed, max_speed)
        look = max(cfg.min_lookahead_m, speed * cfg.reaction_s + speed * speed / (2 * cfg.decel_m_s2)) + cfg.margin_m
        x0, x1 = -cfg.rear_m - cfg.margin_m, cfg.front_m + cfg.margin_m
        y0, y1 = -cfg.half_width_m - cfg.margin_m, cfg.half_width_m + cfg.margin_m
        ux, uy = (vx / math.hypot(vx, vy), vy / math.hypot(vx, vy)) if speed > 1e-3 else (0.0, 0.0)

        def gap(t):                           # distance from the point, moved back by t along u, to the footprint
            px, py = lx - ux * t, ly - uy * t
            return math.hypot(max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1))

        lo, hi = 0.0, look if speed > 1e-3 else 0.0
        for _ in range(40):                   # the gap is convex in t: ternary search
            a, b = lo + (hi - lo) / 3, hi - (hi - lo) / 3
            if gap(a) < gap(b):
                hi = b
            else:
                lo = a
        return gap((lo + hi) / 2)

    def blocking(self, pose, vx, vy, wz=0.0, confirmed_only=True, max_speed=None):
        """Confirmed obstacles intersecting the stopping zone (robot frame test).

        With ``swept_zone`` the zone is the footprint swept along the motion over the stopping distance, and an obstacle
        blocks when it comes within its own radius of it (rounded corners: a track diagonally ahead, beyond the corner of the
        swept area, does not block, which the axis-aligned box of the reference test did).  Rotation sweeps a disc of the footprint's circumscribed radius.  A
        translation that moves away from an obstacle (negative closing speed) is never blocked by it, so the robot can
        always back out of a stop.
        """
        sweep = math.hypot(self.cfg.front_m, self.cfg.half_width_m) + self.cfg.margin_m if abs(wz) > 0.05 else 0.0
        hits = []
        if not self.cfg.swept_zone:
            x0, x1, y0, y1 = self.stopping_zone(pose, vx, vy)
        for tr in (self.confirmed() if confirmed_only else self.tracks):
            lx, ly = pose.to_local(tr.x, tr.y)
            r = tr.radius + self.cfg.obstacle_inflation_m
            if self.cfg.swept_zone:
                inside = self.swept_gap(lx, ly, vx, vy, max_speed) < r
            else:
                inside = x0 - r <= lx <= x1 + r and y0 - r <= ly <= y1 + r
            closing = lx * vx + ly * vy > 0.0
            if (inside and closing) or math.hypot(lx, ly) < sweep + r:
                hits.append((tr, lx, ly))
        return hits


def visible_centroid_offset(ux, uy, hx, hy):
    """Expected offset of the LiDAR point centroid from the centre of an
    axis-aligned box seen from direction (ux, uy) (box -> sensor).

    Points fall on the visible faces in proportion to their projected width; the
    points on a face average to that face's centre.
    """
    d = math.hypot(ux, uy)
    ux, uy = ux / d, uy / d
    wx, wy = 2 * hy * abs(ux), 2 * hx * abs(uy)   # projected widths of the x and y faces
    s = wx + wy
    if s <= 0.0:
        return 0.0, 0.0
    return wx * math.copysign(hx, ux) / s, wy * math.copysign(hy, uy) / s


class LandmarkLocalizer:
    """Absolute pose correction from LiDAR clusters matching known fixed landmarks.

    Each matched landmark gives a position correction under the current heading;
    two landmarks also give a heading correction.  Matching is gated by the current
    uncertainty, so a moving opponent or a person cannot be mistaken for a landmark
    unless it stands exactly where the landmark should be.
    """

    def __init__(self, landmarks, min_points=2, max_cluster_radius=0.06, min_gate_m=0.06, gate_sigma=3.0,
                 sigma_xy=0.015, sigma_yaw=0.02, period_s=0.5):
        self.landmarks = landmarks
        self.min_points = min_points
        self.max_cluster_radius = max_cluster_radius
        self.min_gate_m = min_gate_m
        self.gate_sigma = gate_sigma
        self.sigma_xy = sigma_xy
        self.sigma_yaw = sigma_yaw
        self.period_s = period_s
        self.last_time = -1e9
        self.attempts = 0
        self.matches = 0

    def correction(self, clusters, pose, sigma_xy, t, sigma_yaw=0.0):
        if t - self.last_time < self.period_s:
            return None
        self.attempts += 1
        matched = []
        for name, lx, ly, hx, hy in self.landmarks:
            # Predicted landmark position is uncertain by sigma_xy plus range x sigma_yaw.
            rng = math.hypot(lx - pose.x, ly - pose.y)
            gate = max(self.min_gate_m, self.gate_sigma * math.hypot(sigma_xy, rng * sigma_yaw))
            best = None
            for cx, cy, r, n in clusters:
                if n < self.min_points or r > self.max_cluster_radius + 0.02:
                    continue
                ox, oy = visible_centroid_offset(pose.x - cx, pose.y - cy, hx, hy)
                ccx, ccy = cx - ox, cy - oy
                e = math.hypot(lx - ccx, ly - ccy)
                if e < gate and (best is None or e < best[0]):
                    best = (e, name, lx, ly, ccx, ccy)
            if best:
                matched.append(best)
        if not matched:
            return None
        self.last_time = t
        self.matches += 1
        dyaw = 0.0
        sigma_yaw = 1e3
        x0, y0 = pose.x, pose.y
        if len(matched) >= 2:
            (_, _, l1x, l1y, c1x, c1y), (_, _, l2x, l2y, c2x, c2y) = matched[:2]
            dyaw = math.atan2(l2y - l1y, l2x - l1x) - math.atan2(c2y - c1y, c2x - c1x)
            dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
            sigma_yaw = self.sigma_yaw
        c, s_ = math.cos(dyaw), math.sin(dyaw)
        shifts = []
        for _, name, lx_, ly_, cx, cy in matched:
            # Rotate the observation about the robot by dyaw, then translate onto the landmark.
            rx, ry = cx - x0, cy - y0
            ox, oy = x0 + c * rx - s_ * ry, y0 + s_ * rx + c * ry
            shifts.append((lx_ - ox, ly_ - oy))
        dx = sum(v[0] for v in shifts) / len(shifts)
        dy = sum(v[1] for v in shifts) / len(shifts)
        direction = None
        if len(matched) == 1:
            # One landmark: only its range is independent of our heading error.
            _, _, lx_, ly_, _, _ = matched[0]
            r = math.hypot(lx_ - x0, ly_ - y0)
            direction = ((lx_ - x0) / r, (ly_ - y0) / r)
        return {"x": pose.x + dx, "y": pose.y + dy, "yaw": pose.yaw + dyaw, "sigma_xy": self.sigma_xy,
                "sigma_yaw": sigma_yaw, "direction": direction,
                "landmarks": [m[1] for m in matched], "residual_m": [m[0] for m in matched]}
