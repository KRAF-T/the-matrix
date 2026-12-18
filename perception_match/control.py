"""Pure closed-loop motion and fail-closed sensor checks."""
from dataclasses import dataclass
from math import cos, sin, hypot
from sensor_foundations.contracts import RobotCommand
from .localization import wrap


def clamp(value, limit):
    return max(-limit, min(limit, value))


def waypoint(pose, target, position_tolerance=.025, yaw_tolerance=.05):
    """Return normalized body commands and completion flag for an estimated pose.

    Positive robot-frame Y is left; the actuator contract uses positive right.
    Proportional speed automatically reduces near the target.
    """
    dx, dy = target[0] - pose.x, target[1] - pose.y
    dyaw = wrap(target[2] - pose.yaw)
    if hypot(dx, dy) <= position_tolerance and abs(dyaw) <= yaw_tolerance:
        return RobotCommand(), True
    forward = cos(pose.yaw) * dx + sin(pose.yaw) * dy
    left = -sin(pose.yaw) * dx + cos(pose.yaw) * dy
    return RobotCommand(forward=clamp(forward * 2, .5), right=clamp(-left * 2, .5),
                        turn=clamp(dyaw * 1.2, .45)), False


@dataclass(frozen=True)
class SafetyDecision:
    allowed: bool
    reason: str


class SafetyMonitor:
    """Require fresh, valid sensor acquisitions and conservative clear scans.

    Times use a common simulation clock, and must be checked against advancing
    status time even when measurements stop. Wall-clock watchdogs belong to the
    live runner. Obstacle clearance requires multiple consecutive clear scans.
    """
    def __init__(self, ages=None, clear_scans=2, uncertainty_m=.15, uncertainty_rad=.3):
        self.ages = ages or {'encoder': .25, 'imu': .25, 'lidar': .4, 'camera': .6}
        if clear_scans < 1 or any(age <= 0 for age in self.ages.values()):
            raise ValueError('invalid safety thresholds')
        self.seen = {}
        self.clear_scans = clear_scans
        self.clear_count = 0
        self.blocked = True
        self.max_position_uncertainty = uncertainty_m
        self.max_heading_uncertainty = uncertainty_rad

    def observe(self, kind, timestamp, valid=True):
        if kind not in self.ages:
            raise ValueError('unknown sensor')
        if valid and (kind not in self.seen or timestamp > self.seen[kind]):
            self.seen[kind] = timestamp

    def observe_obstacle(self, blocked):
        if blocked:
            self.blocked, self.clear_count = True, 0
        else:
            self.clear_count += 1
            if self.clear_count >= self.clear_scans:
                self.blocked = False

    def check(self, now, pose):
        for kind, max_age in self.ages.items():
            age = now - self.seen.get(kind, float('-inf'))
            if age < 0 or age > max_age:
                return SafetyDecision(False, f'{kind} missing or stale')
        if pose.inconsistent:
            return SafetyDecision(False, 'wheel and gyro disagree')
        if pose.uncertainty_m > self.max_position_uncertainty or pose.uncertainty_rad > self.max_heading_uncertainty:
            return SafetyDecision(False, 'localization uncertainty')
        if self.blocked:
            return SafetyDecision(False, 'obstacle or unconfirmed clearance')
        return SafetyDecision(True, 'clear')
