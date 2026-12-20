"""Planar state estimation: wheel odometry + gyro heading complementary fusion.

This is intentionally not an EKF.  Heading increments are a weighted blend of
gyro and odometry increments over the same interval (gyro-dominant, because
roller/rotational slip is invisible to encoders).  Position integrates the
odometry translation at the fused heading.  A scalar uncertainty model grows
with distance, rotation, time and detected inconsistencies, and shrinks only
when an absolute observation is accepted.

Translational slip is *not* observable by the IMU unless it also changes yaw,
and accelerometers are never integrated into position; the uncertainty model
therefore grows with travelled distance whatever the IMU says.
"""
from __future__ import annotations

import bisect
import collections
import math
from dataclasses import dataclass, field

from .geometry import Pose2D, wrap
from .imu import GyroHeading
from .odometry import MecanumOdometry, OdometryIncrement, integrate


@dataclass
class EstimatorConfig:
    gyro_weight: float = 0.95
    translation_noise: float = 0.02     # systematic sigma growth per metre travelled (scale error, m/m)
    lateral_noise: float = 0.06         # extra systematic growth per metre of lateral (roller) travel
    random_walk: float = 0.003          # random sigma growth, m per sqrt(m)
    rotation_noise: float = 0.005       # heading sigma growth per radian turned (gyro scale)
    heading_drift_rad_s: float = 0.0005 # heading sigma growth per second of motion (residual gyro bias)
    slip_rate_threshold: float = 0.20   # |w_odom - w_gyro| considered inconsistent (rad/s)
    slip_hold_s: float = 0.15
    residual_threshold: float = 0.05    # wheel consistency residual (m/s)
    slip_penalty_m: float = 0.01        # extra position sigma per second of detected slip
    max_gyro_wait_s: float = 0.15       # odometry waits at most this long for gyro coverage
    zupt_after_s: float = 0.3           # encoders still this long => zero-velocity update
    zupt_bias_gain: float = 0.02        # bias refinement rate while stationary
    fix_sigma_floor_m: float = 0.008    # successive LiDAR fixes have correlated errors: never claim better
    good_xy: float = 0.04
    good_yaw: float = 0.05
    degraded_xy: float = 0.08
    degraded_yaw: float = 0.12


@dataclass
class EstimateSnapshot:
    time_s: float
    pose: Pose2D
    sigma_xy: float
    sigma_yaw: float
    confidence: str
    vx: float
    vy: float
    wz: float
    slip_active: bool
    slip_events: int
    residual_events: int
    fixes: int
    flags: list = field(default_factory=list)

    def to_dict(self):
        return {"t": self.time_s, "x": self.pose.x, "y": self.pose.y, "yaw": self.pose.yaw,
                "sigma_xy": self.sigma_xy, "sigma_yaw": self.sigma_yaw, "confidence": self.confidence,
                "vx": self.vx, "vy": self.vy, "wz": self.wz, "slip": self.slip_active,
                "slip_events": self.slip_events, "residual_events": self.residual_events, "fixes": self.fixes}


class StateEstimator:
    def __init__(self, initial_pose: Pose2D, odometry: MecanumOdometry, gyro: GyroHeading,
                 config: EstimatorConfig | None = None, initial_sigma_xy=0.005, initial_sigma_yaw=0.005):
        self.cfg = config or EstimatorConfig()
        self.odometry = odometry
        self.gyro = gyro
        self.x, self.y, self.yaw = initial_pose.x, initial_pose.y, initial_pose.yaw
        self.sys_xy = initial_sigma_xy      # systematic (correlated) part, grows linearly
        self.var_xy = 0.0                   # random part
        self.var_yaw = initial_sigma_yaw ** 2
        self.time = 0.0
        self.vx = self.vy = self.wz = 0.0
        # Gyro heading history (time, integrated bias-corrected yaw) for interval queries.
        self._gyro_t: list[float] = []
        self._gyro_h: list[float] = []
        self._gyro_heading = 0.0
        self._pending: collections.deque[OdometryIncrement] = collections.deque()
        self.history: collections.deque = collections.deque(maxlen=2000)
        self.slip_time = 0.0
        self.slip_active = False
        self.slip_events = 0
        self.residual_events = 0
        self.fixes = 0
        self.fix_rejections = 0
        self.gyro_fallbacks = 0
        self.last_encoder_time = None
        self.last_imu_time = None
        self.travel_m = 0.0
        self._still: collections.deque = collections.deque()
        self.stationary_since = None   # time since which the controller commands zero velocity
        self.zupt_active = False
        self.zupt_updates = 0
        self.history.append((0.0, self.x, self.y, self.yaw))

    # -- sensor inputs ---------------------------------------------------------
    def on_imu(self, sample):
        self.last_imu_time = sample.metadata.acquisition_time_s
        inc = self.gyro.update(sample)
        if inc is None:
            if not self._gyro_t:
                self._gyro_t.append(sample.metadata.acquisition_time_s)
                self._gyro_h.append(0.0)
            return
        if inc.gap:
            self.var_yaw += (0.002 * inc.dt_s / 0.01) ** 2
        self._gyro_heading += inc.dyaw_rad
        self._gyro_t.append(inc.time_s)
        self._gyro_h.append(self._gyro_heading)
        if len(self._gyro_t) > 4000:
            del self._gyro_t[:2000]
            del self._gyro_h[:2000]
        self._drain(force=False)

    def on_encoders(self, sample):
        self.last_encoder_time = sample.metadata.acquisition_time_s
        inc = self.odometry.update(sample)
        if inc is None:
            return
        self._pending.append(inc)
        self._drain(force=False)

    def set_commanded_stationary(self, stationary: bool, time_s: float):
        """Controller hint: zero velocity is being commanded (needed for zero-velocity
        updates; wheels that do not turn alone cannot tell a stationary robot from a
        slow rotation below encoder resolution)."""
        if not stationary:
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = time_s

    def flush(self, now_s: float):
        """Apply odometry that has waited too long for gyro coverage (missing IMU)."""
        while self._pending and now_s - self._pending[0].time_s > self.cfg.max_gyro_wait_s:
            self._apply(self._pending.popleft(), None)

    # -- internals ---------------------------------------------------------------
    def _gyro_at(self, t):
        ts = self._gyro_t
        if not ts or t < ts[0] or t > ts[-1]:
            return None
        i = bisect.bisect_left(ts, t)
        if ts[i] == t or i == 0:
            return self._gyro_h[i]
        t0, t1 = ts[i - 1], ts[i]
        a = (t - t0) / (t1 - t0)
        return self._gyro_h[i - 1] * (1 - a) + self._gyro_h[i] * a

    def _drain(self, force):
        while self._pending:
            inc = self._pending[0]
            if not self._gyro_t or self._gyro_t[-1] < inc.time_s:
                return
            h1 = self._gyro_at(inc.time_s)
            h0 = self._gyro_at(inc.time_s - inc.dt_s)
            self._pending.popleft()
            self._apply(inc, None if h0 is None or h1 is None else h1 - h0)

    def _apply(self, inc: OdometryIncrement, gyro_dyaw):
        cfg = self.cfg
        # Stationarity from the *net* wheel motion over a window (single-tick encoder
        # noise is zero-mean; slow creeping motion is not).
        self._still.append((inc.time_s, inc.dx_m, inc.dy_m, inc.dyaw_rad))
        while self._still and self._still[0][0] < inc.time_s - cfg.zupt_after_s:
            self._still.popleft()
        span = inc.time_s - self._still[0][0] + inc.dt_s
        net = (sum(v[1] for v in self._still), sum(v[2] for v in self._still), sum(v[3] for v in self._still))
        commanded_still = self.stationary_since is not None and inc.time_s - self.stationary_since >= cfg.zupt_after_s
        self.zupt_active = (commanded_still and span >= cfg.zupt_after_s * 0.9
                            and math.hypot(net[0], net[1]) < 0.0008 and abs(net[2]) < 0.004)
        if self.zupt_active and gyro_dyaw is not None:
            # Zero-velocity update: wheels have not moved, so the residual gyro rate is
            # bias; refine it and do not integrate it into the heading.  (Rotation with
            # every wheel locked is not physically possible for this base.)
            self.gyro.bias += cfg.zupt_bias_gain * gyro_dyaw / inc.dt_s
            self.zupt_updates += 1
            gyro_dyaw = 0.0
        if gyro_dyaw is None:
            fused = inc.dyaw_rad
            self.gyro_fallbacks += 1
            self.var_yaw += (cfg.rotation_noise * 5 * abs(inc.dyaw_rad)) ** 2
        else:
            mismatch = abs(inc.dyaw_rad - gyro_dyaw) / inc.dt_s
            # Wheels that disagree with the gyro are slipping: trust the gyro alone.
            fused = gyro_dyaw if mismatch > cfg.slip_rate_threshold else (
                cfg.gyro_weight * gyro_dyaw + (1 - cfg.gyro_weight) * inc.dyaw_rad)
            if mismatch > cfg.slip_rate_threshold:
                self.slip_time += inc.dt_s
            else:
                self.slip_time = max(0.0, self.slip_time - inc.dt_s)
            was = self.slip_active
            self.slip_active = self.slip_time >= cfg.slip_hold_s
            if self.slip_active and not was:
                self.slip_events += 1
        if abs(inc.residual_m_s) > cfg.residual_threshold:
            self.residual_events += 1
        self.x, self.y, self.yaw = integrate((self.x, self.y, self.yaw), inc, fused)
        self.yaw = wrap(self.yaw)
        dist = math.hypot(inc.dx_m, inc.dy_m)
        self.travel_m += dist
        sys_growth = cfg.translation_noise * dist + cfg.lateral_noise * abs(inc.dy_m)
        sys_growth += math.sqrt(self.var_yaw) * dist  # heading error couples into position
        if self.slip_active:
            sys_growth += cfg.slip_penalty_m * inc.dt_s
        self.sys_xy += sys_growth
        self.var_xy += cfg.random_walk ** 2 * dist
        moving = dist > 1e-5 or abs(fused) > 1e-5
        self.var_yaw += (cfg.rotation_noise * abs(fused)) ** 2 + (cfg.heading_drift_rad_s ** 2 * inc.dt_s if moving else 0.0)
        self.vx, self.vy, self.wz = inc.vx_m_s, inc.vy_m_s, fused / inc.dt_s
        self.time = inc.time_s
        self.history.append((self.time, self.x, self.y, self.yaw))

    # -- absolute corrections ------------------------------------------------------
    def apply_absolute(self, time_s, x, y, yaw, sigma_xy, sigma_yaw, gate_sigma=3.0, direction=None):
        """Fuse an absolute pose observation taken at time_s (scalar Kalman-style).

        ``direction`` (unit vector) restricts the position correction to that axis,
        e.g. the range direction of a single landmark: the perpendicular component
        depends on the heading and is not observed.  The isotropic uncertainty is then
        only partly reduced (the unobserved axis keeps its prior).
        """
        past = self.pose_at(time_s)
        if past is None:
            return False
        dx, dy, dyaw = x - past.x, y - past.y, wrap(yaw - past.yaw)
        if direction is not None:
            proj = dx * direction[0] + dy * direction[1]
            dx, dy = proj * direction[0], proj * direction[1]
        prior = self.sigma_xy ** 2
        s_xy = math.sqrt(prior + sigma_xy ** 2)
        s_yaw = math.sqrt(self.var_yaw + sigma_yaw ** 2)
        if math.hypot(dx, dy) > gate_sigma * s_xy + 0.01 or abs(dyaw) > gate_sigma * s_yaw + 0.02:
            self.fix_rejections += 1
            return False
        k_xy = prior / (prior + sigma_xy ** 2)
        k_yaw = self.var_yaw / (self.var_yaw + sigma_yaw ** 2)
        self.x += k_xy * dx
        self.y += k_xy * dy
        self.yaw = wrap(self.yaw + k_yaw * dyaw)
        posterior = prior * (1 - k_xy)
        if direction is not None:
            posterior = 0.5 * (posterior + prior)
        self.sys_xy, self.var_xy = max(math.sqrt(posterior), self.cfg.fix_sigma_floor_m), 0.0
        self.var_yaw *= (1 - k_yaw)
        self.fixes += 1
        self.history.append((self.time, self.x, self.y, self.yaw))
        return True

    # -- queries ---------------------------------------------------------------------
    @property
    def sigma_xy(self) -> float:
        return math.sqrt(self.sys_xy ** 2 + self.var_xy)

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)

    def pose_at(self, t) -> Pose2D | None:
        h = self.history
        if not h:
            return None
        if t >= h[-1][0]:
            # Extrapolate briefly with the current velocity.
            dt = min(t - h[-1][0], 0.2)
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            return Pose2D(self.x + (c * self.vx - s * self.vy) * dt, self.y + (s * self.vx + c * self.vy) * dt, self.yaw + self.wz * dt)
        if t <= h[0][0]:
            return Pose2D(*h[0][1:])
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if h[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        t0, x0, y0, a0 = h[lo]
        t1, x1, y1, a1 = h[hi]
        a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return Pose2D(x0 + a * (x1 - x0), y0 + a * (y1 - y0), a0 + a * wrap(a1 - a0))

    def snapshot(self) -> EstimateSnapshot:
        sxy, syaw = self.sigma_xy, math.sqrt(self.var_yaw)
        cfg = self.cfg
        if sxy <= cfg.good_xy and syaw <= cfg.good_yaw:
            conf = "good"
        elif sxy <= cfg.degraded_xy and syaw <= cfg.degraded_yaw:
            conf = "degraded"
        else:
            conf = "lost"
        snap = EstimateSnapshot(self.time, self.pose, sxy, syaw, conf, self.vx, self.vy, self.wz,
                                self.slip_active, self.slip_events, self.residual_events, self.fixes)
        snap.flags = ["zupt"] if self.zupt_active else []
        return snap
