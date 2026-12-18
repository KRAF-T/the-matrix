"""Mecanum wheel odometry from cumulative encoder ticks.

Conventions (docs/sensor-foundations.md): ``robot_base`` is +X forward, +Y left,
+Z up; positive yaw turns left.  Positive wheel ticks mean the wheel rolls
forward.  Wheel identifiers travel with every sample, so the configurable output
order is resolved by name, never by position.

Inverse kinematics used by the simulator (``mecanum.gd``) with lever
``L = half_track + half_wheelbase`` and lateral velocity ``vy`` (left):

    FL = vx - vy - L*w     RL = vx + vy - L*w
    FR = vx + vy + L*w     RR = vx - vy + L*w

The forward solution is the least-squares inverse; the fourth, orthogonal
combination ``(FL - RL + FR - RR)/4`` is a consistency residual that is zero for
rolling without slip and grows with roller slip or a wrong wheel model.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

WHEELS = ("front_left", "rear_left", "front_right", "rear_right")


@dataclass(frozen=True)
class WheelGeometry:
    radius_m: float
    half_track_m: float
    half_wheelbase_m: float

    @property
    def lever_m(self) -> float:
        return self.half_track_m + self.half_wheelbase_m

    @classmethod
    def from_configuration(cls, configuration: dict) -> "WheelGeometry":
        physical = configuration.get("physical_provisional", {})
        return cls(float(physical.get("wheel_radius_m", 0.042)),
                   float(physical.get("wheel_half_track_m", 0.1215)),
                   float(physical.get("wheel_half_wheelbase_m", 0.092)))


@dataclass(frozen=True)
class OdometryIncrement:
    time_s: float
    dt_s: float
    dx_m: float          # robot_base displacement at the previous heading (forward)
    dy_m: float          # (left)
    dyaw_rad: float
    vx_m_s: float
    vy_m_s: float
    wz_rad_s: float
    residual_m_s: float  # orthogonal wheel-consistency residual (tangential speed)
    gap: bool            # a sequence discontinuity preceded this sample


class MecanumOdometry:
    def __init__(self, geometry: WheelGeometry):
        self.geometry = geometry
        self.last_ticks: dict[str, int] | None = None
        self.last_time: float | None = None
        self.last_sequence: int | None = None
        self.samples = 0
        self.gaps = 0
        self.rejected = 0

    def wheel_angles(self, sample) -> dict[str, float]:
        tpr = float(sample.ticks_per_revolution)
        return {w: 2 * math.pi * t / tpr for w, t in zip(sample.wheel_ids, sample.cumulative_ticks)}

    def update(self, sample) -> OdometryIncrement | None:
        if set(sample.wheel_ids) != set(WHEELS):
            self.rejected += 1
            return None
        ticks = dict(zip(sample.wheel_ids, sample.cumulative_ticks))
        t = sample.metadata.acquisition_time_s
        seq = sample.metadata.sequence
        if self.last_ticks is None:
            self.last_ticks, self.last_time, self.last_sequence = ticks, t, seq
            return None
        dt = t - self.last_time
        if dt <= 0:
            self.rejected += 1
            return None
        gap = self.last_sequence is not None and seq != self.last_sequence + 1
        self.gaps += int(gap)
        r = self.geometry.radius_m
        tpr = float(sample.ticks_per_revolution)
        d = {w: (ticks[w] - self.last_ticks[w]) * 2 * math.pi * r / tpr for w in WHEELS}
        fl, rl, fr, rr = d["front_left"], d["rear_left"], d["front_right"], d["rear_right"]
        dx = (fl + rl + fr + rr) / 4.0
        dy = (-fl + rl + fr - rr) / 4.0
        dyaw = (-fl - rl + fr + rr) / (4.0 * self.geometry.lever_m)
        residual = (fl - rl + fr - rr) / 4.0
        self.last_ticks, self.last_time, self.last_sequence = ticks, t, seq
        self.samples += 1
        return OdometryIncrement(t, dt, dx, dy, dyaw, dx / dt, dy / dt, dyaw / dt, residual / dt, gap)


def integrate(pose, inc: OdometryIncrement, heading_increment: float | None = None):
    """Midpoint integration of a body increment; returns (x, y, yaw)."""
    x, y, yaw = pose
    dyaw = inc.dyaw_rad if heading_increment is None else heading_increment
    mid = yaw + dyaw / 2.0
    c, s = math.cos(mid), math.sin(mid)
    return x + c * inc.dx_m - s * inc.dy_m, y + s * inc.dx_m + c * inc.dy_m, yaw + dyaw
