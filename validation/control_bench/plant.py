"""Fast closed-loop bench for the pose controller (CONTROL-LOOP-STABILITY-001).

A planar Mecanum chassis with the simulator's drivetrain limits (wheel acceleration and deceleration, motor lag,
wheel speed saturation, payload), driven by a controller called at a chosen rate with jitter, a command latency
(bridge + queue) and an estimated pose that is late, noisy and corrected by periodic jumps (LiDAR-like fixes).

It does not replace the Godot simulator (contacts, real sensors, estimator): it isolates the timing problem so
that 8/15/30/60 Hz, latency and jitter can be swept in seconds, deterministically (seeded).  All times are
simulated; nothing here runs in real time.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field, replace

from autonomy.geometry import Pose2D, wrap

PHYSICS_DT = 1.0 / 120.0


@dataclass(frozen=True)
class DrivetrainProfile:
    """Drivetrain limits expressed at the wheel rim (m/s, m/s^2)."""
    name: str
    accel: float              # wheel acceleration limit
    decel: float              # wheel deceleration limit
    motor_delay_s: float      # first-order motor lag
    max_wheel_speed: float    # rim speed saturation
    lever: float = 0.2135     # half track + half wheelbase
    payload_accel_scale: float = 1.0
    slip: float = 0.0         # fraction of commanded body velocity lost (scaled randomly per run)


R = 0.042
PROFILES = {
    # dynamics_profiles.json "nominal" with the stack configuration override max_wheel_rad_s = 30
    "nominal": DrivetrainProfile("nominal", 70 * R, 95 * R, 0.025, 30 * R, payload_accel_scale=0.8, slip=0.02),
    # dynamics_profiles.json "stress" (wheel speed also raised to 30 rad/s by the stack override)
    "stress": DrivetrainProfile("stress", 30 * R, 50 * R, 0.05, 30 * R, payload_accel_scale=0.65, slip=0.10),
    # Rev D (PR #13, not merged here): 2.5 m/s^2 linear limit, wheel 60 mm, lever 0.235 m, estimated lag
    "revd": DrivetrainProfile("revd", 2.5, 2.5, 0.03, 1.5, lever=0.235, payload_accel_scale=0.85, slip=0.03),
}


@dataclass
class TimingProfile:
    rate_hz: float = 30.0
    jitter: float = 0.0             # relative jitter of the loop period (uniform +-)
    latency_s: float = 0.0          # command latency (issue -> applied), on top of the next physics tick
    latency_jitter_s: float = 0.0
    pose_age_s: float = 0.025       # estimator lag (pose given to the controller describes t - pose_age)
    stall_every_s: float = 0.0      # occasional long loop interruption (0: none)
    stall_s: float = 0.0


@dataclass
class EstimateProfile:
    noise_m: float = 0.0003         # white noise on the estimate
    noise_rad: float = 0.0008
    drift_m_per_m: float = 0.01     # odometry drift per metre travelled (random walk)
    fix_period_s: float = 0.1       # absolute fix (LiDAR at 10 Hz) pulls the estimate towards the truth
    fix_gain: float = 0.3
    fix_noise_m: float = 0.002


ESTIMATES = {
    "smooth": EstimateProfile(),
    # Mirror-match localisation reported in docs/control-loop-rate-oscillation.md: LiDAR corrections of 1-4 cm.
    "jumpy": EstimateProfile(noise_m=0.0005, fix_period_s=0.5, fix_gain=0.6, fix_noise_m=0.015, drift_m_per_m=0.04),
}


@dataclass
class Maneuver:
    name: str
    start: Pose2D
    goal: Pose2D
    limits: dict
    rotate_first: bool = False
    payload: bool = False
    timeout_s: float = 8.0


@dataclass
class Trace:
    t: list = field(default_factory=list)
    truth: list = field(default_factory=list)
    estimate: list = field(default_factory=list)
    cmd: list = field(default_factory=list)
    done_t: float | None = None


class Plant:
    def __init__(self, profile: DrivetrainProfile, rng: random.Random, payload=False):
        self.p = profile
        self.rng = rng
        self.payload = payload
        self.pose = [0.0, 0.0, 0.0]
        self.wheels = [0.0, 0.0, 0.0, 0.0]        # rim speeds
        self.target = [0.0, 0.0, 0.0, 0.0]
        self.lagged = [0.0, 0.0, 0.0, 0.0]
        self.slip = profile.slip * rng.uniform(0.5, 1.5)

    def command(self, vx, vy, wz, max_linear):
        L = self.p.lever
        rim = [vx + vy - L * wz, vx - vy - L * wz, vx - vy + L * wz, vx + vy + L * wz]
        # Simulator: normalised commands are scaled by robot_max_speed, then the wheels by their own limit.
        peak = max(abs(v) for v in rim)
        cap = min(max_linear, self.p.max_wheel_speed)
        s = min(1.0, cap / peak) if peak > 0 else 1.0
        self.target = [v * s for v in rim]

    def step(self, dt):
        a = self.p.accel * (self.p.payload_accel_scale if self.payload else 1.0)
        d = self.p.decel * (self.p.payload_accel_scale if self.payload else 1.0)
        k = dt / max(dt, self.p.motor_delay_s)
        for i in range(4):
            self.lagged[i] += (self.target[i] - self.lagged[i]) * k
            err = self.lagged[i] - self.wheels[i]
            limit = (a if abs(self.lagged[i]) > abs(self.wheels[i]) and self.lagged[i] * self.wheels[i] >= 0 else d) * dt
            self.wheels[i] += max(-limit, min(limit, err))
        fl, rl, fr, rr = self.wheels
        vx = (fl + rl + fr + rr) / 4.0
        vy = (fl - rl - fr + rr) / 4.0
        wz = (-fl - rl + fr + rr) / (4.0 * self.p.lever)
        vx, vy, wz = vx * (1 - self.slip), vy * (1 - 2 * self.slip), wz * (1 - self.slip)
        x, y, yaw = self.pose
        mid = yaw + 0.5 * wz * dt
        c, s = math.cos(mid), math.sin(mid)
        self.pose = [x + (vx * c - vy * s) * dt, y + (vx * s + vy * c) * dt, wrap(yaw + wz * dt)]
        return vx, vy, wz


def run_maneuver(controller_cls, limits_cls, maneuver: Maneuver, profile: DrivetrainProfile, timing: TimingProfile,
                 estimate: EstimateProfile, seed=0, max_linear=1.2, max_turn=3.0, control_module=None):
    """Simulate one maneuver; returns (Trace, metrics)."""
    rng = random.Random(seed)
    plant = Plant(profile, rng, maneuver.payload)
    plant.pose = [maneuver.start.x, maneuver.start.y, maneuver.start.yaw]
    if control_module is not None:
        control_module.MAX_LINEAR_M_S, control_module.MAX_TURN_RAD_S = max_linear, max_turn
    ctrl = controller_cls()
    limits = limits_cls(**{k: v for k, v in maneuver.limits.items() if k in limits_cls.__dataclass_fields__})
    ctrl.set_goal(maneuver.goal, maneuver.rotate_first, limits)
    history = []                     # (t, truth pose) for the late estimate
    est_err = [0.0, 0.0, 0.0]        # estimate - truth (drift + fixes)
    pending = []                     # (apply_t, (vx, vy, wz))
    trace = Trace()
    t = 0.0
    next_ctrl = 0.0
    next_fix = estimate.fix_period_s
    next_stall = timing.stall_every_s if timing.stall_every_s > 0 else math.inf
    travelled = 0.0
    while t < maneuver.timeout_s:
        history.append((t, tuple(plant.pose)))
        if t >= next_fix:
            next_fix += estimate.fix_period_s
            for i in range(2):
                est_err[i] += (rng.gauss(0, estimate.fix_noise_m) - est_err[i]) * estimate.fix_gain
            est_err[2] *= 1 - estimate.fix_gain
        if t + 1e-9 >= next_ctrl:
            # Estimated pose: truth pose_age ago, plus drift/fix error and noise.
            age_t = t - timing.pose_age_s
            past = history[0][1]
            for ht, hp in reversed(history):
                if ht <= age_t:
                    past = hp
                    break
            est = Pose2D(past[0] + est_err[0] + rng.gauss(0, estimate.noise_m),
                         past[1] + est_err[1] + rng.gauss(0, estimate.noise_m),
                         wrap(past[2] + est_err[2] + rng.gauss(0, estimate.noise_rad)))
            try:
                cmd, done = ctrl.step(est, t, max(0.0, age_t))
            except TypeError:                      # legacy controller: no pose time
                cmd, done = ctrl.step(est, t)
            if done and trace.done_t is None:
                trace.done_t = t
            lat = max(0.0, timing.latency_s + rng.uniform(-timing.latency_jitter_s, timing.latency_jitter_s))
            pending.append((t + lat, (cmd.vx, cmd.vy, cmd.wz)))
            trace.t.append(t)
            trace.truth.append(tuple(plant.pose))
            trace.estimate.append((est.x, est.y, est.yaw))
            trace.cmd.append((cmd.vx, cmd.vy, cmd.wz))
            period = 1.0 / timing.rate_hz * (1 + rng.uniform(-timing.jitter, timing.jitter))
            next_ctrl = t + period
            if t >= next_stall:
                next_ctrl += timing.stall_s
                next_stall += timing.stall_every_s
            if trace.done_t is not None and t - trace.done_t > 1.0:
                break
        # Commands take effect at the first physics tick after their latency (like the bridge queue).
        while pending and pending[0][0] <= t + 1e-9:
            _, (vx, vy, wz) = pending.pop(0)
            plant.command(vx, vy, wz, max_linear)
        before = plant.pose[:2]
        plant.step(PHYSICS_DT)
        step_len = math.hypot(plant.pose[0] - before[0], plant.pose[1] - before[1])
        travelled += step_len
        for i in range(2):
            est_err[i] += rng.gauss(0, estimate.drift_m_per_m * math.sqrt(step_len) * 0.1) if step_len > 0 else 0.0
        t += PHYSICS_DT
    return trace, metrics(trace, maneuver, limits)


def metrics(trace: Trace, maneuver: Maneuver, limits) -> dict:
    g = maneuver.goal
    tol, ytol = limits.pos_tolerance, limits.yaw_tolerance

    def err(p):
        return math.hypot(p[0] - g.x, p[1] - g.y), abs(wrap(p[2] - g.yaw))

    errs = [err(p) for p in trace.truth]
    est_errs = [err(p) for p in trace.estimate]
    final_d, final_y = errs[-1] if errs else (math.inf, math.inf)
    est_d, est_y = est_errs[-1] if est_errs else (math.inf, math.inf)
    # Oscillation: sign changes of the commanded velocity projected on the goal direction, once the robot is
    # within 5 tolerances (a converging approach has none; chattering around the goal has many).
    reversals = 0
    turn_reversals = 0
    last_sign = 0
    last_wsign = 0
    for (d, y), c, p in zip(est_errs, trace.cmd, trace.estimate):
        if d > 5 * tol and y > 5 * ytol:
            continue
        gx, gy = g.x - p[0], g.y - p[1]
        cy, sy = math.cos(p[2]), math.sin(p[2])
        wx, wy = c[0] * cy - c[1] * sy, c[0] * sy + c[1] * cy      # command in world frame
        proj = wx * gx + wy * gy
        sign = (proj > 1e-4) - (proj < -1e-4)
        if sign and last_sign and sign != last_sign:
            reversals += 1
        if sign:
            last_sign = sign
        wsign = (c[2] > 1e-3) - (c[2] < -1e-3)
        if wsign and last_wsign and wsign != last_wsign:
            turn_reversals += 1
        if wsign:
            last_wsign = wsign
    # Overshoot: furthest truth position beyond the goal along the initial approach direction.
    sx, sy = maneuver.start.x, maneuver.start.y
    L = math.hypot(g.x - sx, g.y - sy)
    overshoot = 0.0
    if L > 1e-6:
        ux, uy = (g.x - sx) / L, (g.y - sy) / L
        overshoot = max(0.0, max(((p[0] - g.x) * ux + (p[1] - g.y) * uy) for p in trace.truth))
    peak_speed = max((math.hypot(c[0], c[1]) for c in trace.cmd), default=0.0)
    # Moving after "done": the last second of commands should be zero.
    tail = [c for t, c in zip(trace.t, trace.cmd) if trace.done_t is not None and t > trace.done_t]
    chatter = sum(1 for c in tail if abs(c[0]) + abs(c[1]) + abs(c[2]) > 1e-6)
    return {"done": trace.done_t is not None, "done_t": trace.done_t, "final_error_m": final_d,
            "final_error_rad": final_y, "overshoot_m": overshoot, "reversals": reversals,
            "turn_reversals": turn_reversals, "peak_speed": peak_speed, "post_done_commands": chatter,
            # Convergence is judged on the estimate (what the controller can know); the truth error adds the
            # localisation error of the estimate.
            "final_estimate_error_m": est_d, "final_estimate_error_rad": est_y,
            # Converged: the controller reported the goal reached (within tolerance for settle_s on its estimate).
            "converged": trace.done_t is not None,
            "error_at_done_m": errs[trace.t.index(trace.done_t)][0] if trace.done_t is not None else None}


def with_limits(base: dict, **kw):
    out = dict(base)
    out.update(kw)
    return out


def scaled(m: Maneuver, **kw) -> Maneuver:
    return replace(m, **kw)
