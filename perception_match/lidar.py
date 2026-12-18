"""Conservative robot-relative clustering for progressive LiDAR scans."""
from dataclasses import dataclass
from math import cos, sin, hypot, isfinite


@dataclass(frozen=True)
class Obstacle:
    points: tuple
    distance_m: float


def clusters(scan, gap_m=.08, min_points=2):
    """Reject invalid points and split on angular gaps or Euclidean separation.

    Returns points in the sensor's scan plane. Progressive scans are not deskewed;
    callers must stop or compensate if motion during a scan exceeds the limit.
    """
    if gap_m <= 0 or min_points < 1:
        raise ValueError('invalid clustering parameters')
    if not scan.metadata.valid:
        return []
    groups, current = [], []
    for i, (distance, valid) in enumerate(zip(scan.distances_m, scan.valid_points)):
        if valid and isfinite(distance) and scan.min_range_m <= distance <= scan.max_range_m:
            angle = scan.angle_min_rad + i * scan.angle_increment_rad
            point = (distance * cos(angle), distance * sin(angle), scan.start_time_s + scan.point_time_offsets_s[i])
            if current and hypot(point[0]-current[-1][0], point[1]-current[-1][1]) > gap_m:
                groups.append(current)
                current = []
            current.append(point)
        elif current:
            groups.append(current)
            current = []
    if current:
        groups.append(current)
    return [Obstacle(tuple(group), min(hypot(p[0], p[1]) for p in group))
            for group in groups if len(group) >= min_points]


def stop_required(obstacles, forward_m_s, left_m_s, radius_m=.20, reaction_s=.3, decel_m_s2=.5):
    """Circular swept stopping zone; conservative and independent of direction."""
    if decel_m_s2 <= 0 or radius_m < 0 or reaction_s < 0:
        raise ValueError('invalid stopping zone')
    speed = hypot(forward_m_s, left_m_s)
    distance = radius_m + speed * reaction_s + speed * speed / (2 * decel_m_s2)
    return any(obstacle.distance_m <= distance for obstacle in obstacles)
