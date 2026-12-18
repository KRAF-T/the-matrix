"""Gyroscope heading integration with stationary bias estimation.

The IMU frame is related to ``robot_base`` by the calibration mount
``R_x(roll) R_y(pitch) R_z(yaw)``.  Only the yaw rate (robot_base +Z component of
the angular velocity) is integrated.  Accelerometer data are used only as a
stationarity cue and for logging; they are never double-integrated into position.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


def _rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rx = ((1, 0, 0), (0, cr, -sr), (0, sr, cr))
    ry = ((cp, 0, sp), (0, 1, 0), (-sp, 0, cp))
    rz = ((cy, -sy, 0), (sy, cy, 0), (0, 0, 1))

    def mul(a, b):
        return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))
    return mul(mul(rx, ry), rz)


@dataclass(frozen=True)
class GyroIncrement:
    time_s: float
    dt_s: float
    yaw_rate_rad_s: float     # bias-corrected, robot_base +Z
    dyaw_rad: float
    gap: bool
    specific_force_norm: float


class GyroHeading:
    def __init__(self, mount: dict | None = None, gravity: float = 9.8, max_dt_s: float = 0.1):
        rpy = (mount or {}).get("rpy_rad", [0.0, 0.0, 0.0])
        self.base_from_imu = _rot(*rpy)
        self.gravity = gravity
        self.max_dt_s = max_dt_s
        self.bias = 0.0
        self.bias_samples = 0
        self._bias_sum = 0.0
        self.last_time: float | None = None
        self.last_sequence: int | None = None
        self.last_rate = 0.0
        self.gaps = 0
        self.samples = 0

    def yaw_rate(self, sample) -> float:
        w = sample.angular_velocity_rad_s
        row = self.base_from_imu[2]
        return row[0] * w[0] + row[1] * w[1] + row[2] * w[2]

    def observe_stationary(self, sample):
        """Accumulate a bias estimate while the robot is known to be stationary."""
        self._bias_sum += self.yaw_rate(sample)
        self.bias_samples += 1
        self.bias = self._bias_sum / self.bias_samples

    def update(self, sample) -> GyroIncrement | None:
        t = sample.metadata.acquisition_time_s
        seq = sample.metadata.sequence
        rate = self.yaw_rate(sample) - self.bias
        fnorm = math.sqrt(sum(v * v for v in sample.specific_force_m_s2))
        if self.last_time is None:
            self.last_time, self.last_sequence, self.last_rate = t, seq, rate
            return None
        dt = t - self.last_time
        if dt <= 0:
            return None
        gap = seq != self.last_sequence + 1
        self.gaps += int(gap)
        # Trapezoidal integration; across long gaps the rate is unknown, so the
        # increment is still integrated but flagged so the estimator can widen
        # its heading uncertainty.
        dyaw = 0.5 * (rate + self.last_rate) * dt
        self.last_time, self.last_sequence, self.last_rate = t, seq, rate
        self.samples += 1
        return GyroIncrement(t, dt, rate, dyaw, gap or dt > self.max_dt_s, fnorm)
