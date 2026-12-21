"""Closed-loop motion on the estimated pose (holonomic mecanum base).

The controller maps a world-frame pose error to a robot-frame body velocity.  Commands are normalised to the
simulator bridge (forward/right in units of ``MAX_LINEAR_M_S``, turn in units of ``MAX_TURN_RAD_S``).

It is written for a command loop whose period and delay are not known in advance and change during a match
(CONTROL-LOOP-STABILITY-001, docs/control-loop-stability.md):

* **Measured command interval.**  The period ``T`` is the interval between two calls (simulation time), smoothed
  but never below the last interval, so a sudden slowdown is taken into account at once.
* **Delay compensation.**  The pose given to the controller is ``pose_age`` old (estimator latency) and the new
  command acts until the next one.  The error is computed on the pose predicted with the commands already sent
  (bounded horizon ``max_prediction_s``), and the braking profile accounts for the delay:
  ``v <= sqrt((a tau)^2 + 2 a d) - a tau`` with ``tau = T + latency_s`` (stops within ``d`` although the
  command is only revised every ``T``).
* **Gain bounded by the period.**  ``k_eff = min(k, gain_period_product / T)``: the discrete proportional loop
  stays well damped (``k T <= 0.5``) when the loop slows down.  Maximum speeds are never reduced by the period;
  only the approach (gain and braking) adapts.
* **Vector limits.**  The acceleration limit applies to the velocity vector (not each axis), the turn rate has
  its own acceleration limit, and the command is scaled as a whole when a Mecanum wheel would saturate, so the
  direction of motion is kept.
* **No chattering near the goal.**  The minimum speed / turn rate (to overcome the drivetrain at very small
  commands) never moves the robot more than half the remaining error in one period.  Once within tolerance the
  controller **holds** (zero command) until the error leaves a wider band (``hold_exit_factor`` x tolerance) or
  stays out of tolerance for ``hold_exit_s``: estimate noise does not restart the motion, a real offset does.
* **Localisation jumps and stale poses.**  A jump of the estimate is counted (``jumps``); the vector
  acceleration limit smooths the reaction.  A pose older than ``stale_pose_s`` reduces the speed (to zero at
  twice that age) instead of extrapolating further.
"""
from __future__ import annotations

import collections
import math
from dataclasses import dataclass

from .geometry import Pose2D, wrap

MAX_LINEAR_M_S = 0.35
MAX_TURN_RAD_S = 1.6


@dataclass
class MotionLimits:
    max_speed: float = 0.30
    max_turn: float = 1.2
    accel: float = 0.5
    turn_accel: float = 3.0
    k_pos: float = 2.0
    k_yaw: float = 2.5
    min_speed: float = 0.015
    min_turn: float = 0.06
    pos_tolerance: float = 0.01
    yaw_tolerance: float = 0.02
    settle_s: float = 0.15
    # Loop-timing robustness (see module docstring).
    gain_period_product: float = 0.5     # k_eff * T bound
    latency_s: float = 0.010             # actuation delay beyond the command period (bridge + first physics tick)
    max_prediction_s: float = 0.15       # longest prediction horizon of the delay compensation
    hold_exit_factor: float = 2.0        # leave the hold when the error exceeds this many tolerances...
    hold_exit_s: float = 0.2             # ...or stays out of tolerance this long
    stale_pose_s: float = 0.25           # pose age beyond which the speed is reduced
    jump_m: float = 0.02                 # estimate change not explained by the commands: counted as a jump
    wheel_lever_m: float = 0.2135        # half track + half wheelbase (Mecanum saturation)
    # Low-traction recovery (off by default: 1.0 / 0.0).  Commands near the minimum speed may not break the wheels away on
    # a slippery surface: when the error has not shrunk for ``stall_s`` the minimum speed/turn is raised by 1.5x (up to
    # ``breakaway_boost_max``) until the robot moves again, then relaxed.  A goal that stays within ``relax_factor`` x
    # the tolerance for ``relax_after_s`` without reaching the tolerance itself is accepted (the residual is beyond what
    # the drivetrain can resolve there, and below what the grasp needs).
    breakaway_boost_max: float = 1.0
    stall_s: float = 0.8
    stall_progress_m: float = 0.0006
    stall_progress_rad: float = 0.003
    relax_after_s: float = 0.0
    relax_factor: float = 4.0


@dataclass
class BodyCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    def normalised(self):
        """(forward, right, turn) in bridge units."""
        return (max(-1.0, min(1.0, self.vx / MAX_LINEAR_M_S)),
                max(-1.0, min(1.0, -self.vy / MAX_LINEAR_M_S)),
                max(-1.0, min(1.0, self.wz / MAX_TURN_RAD_S)))

    @property
    def is_zero(self):
        return abs(self.vx) < 1e-6 and abs(self.vy) < 1e-6 and abs(self.wz) < 1e-6


def braking_speed(distance, accel, tau):
    """Largest speed from which a robot that revises its command every ``tau`` stops within ``distance``."""
    if distance <= 0.0 or accel <= 0.0:
        return 0.0
    at = accel * tau
    return math.sqrt(at * at + 2.0 * accel * distance) - at


class PoseController:
    """Drive to a goal pose; ``rotate_first`` turns before translating."""

    PERIOD_SMOOTHING = 0.3

    def __init__(self, limits: MotionLimits | None = None):
        self.limits = limits or MotionLimits()
        self.goal: Pose2D | None = None
        self.rotate_first = False
        self.reached_since: float | None = None
        self.holding = False
        self._outside_since: float | None = None
        self.period: float | None = None
        self.jumps = 0
        self.last_debug: dict = {}
        self._last = BodyCommand()
        self._last_t: float | None = None
        self._history: collections.deque = collections.deque(maxlen=64)   # (t, BodyCommand) sent
        self._last_pose: Pose2D | None = None
        self.boost_v = 1.0                     # breakaway factors on the minimum speed / turn (low-traction recovery),
        self.boost_w = 1.0                     # one per axis: a robot creeping in x must not hide a yaw that does not move
        self.stall_events = 0
        self.relaxed_goals = 0
        self._stall_ref: tuple | None = None   # (t, dist, |yaw error|) at the start of the current progress window
        self._relaxed_since: float | None = None

    def set_goal(self, goal: Pose2D, rotate_first=False, limits: MotionLimits | None = None):
        self.goal = goal
        self.rotate_first = rotate_first
        if limits is not None:
            self.limits = limits
        self.reached_since = None
        self.holding = False
        self.boost_v = self.boost_w = 1.0
        self._stall_ref = self._relaxed_since = None

    def errors(self, pose: Pose2D):
        g = self.goal
        ex, ey = pose.to_local(g.x, g.y)
        return ex, ey, wrap(g.yaw - pose.yaw)

    # -- timing ---------------------------------------------------------------------------------------------------
    def _update_period(self, t):
        if self._last_t is None:
            return None
        dt = t - self._last_t
        if not 0.0 < dt < 1.0:
            return self.period
        smooth = dt if self.period is None else (1 - self.PERIOD_SMOOTHING) * self.period + self.PERIOD_SMOOTHING * dt
        self.period = smooth
        return max(smooth, dt)

    def predict(self, pose: Pose2D, pose_time: float | None, t: float) -> Pose2D:
        """Pose at ``t`` from the estimate at ``pose_time`` and the commands sent since (bounded horizon)."""
        if pose_time is None or not self._history:
            return pose
        start = max(pose_time, t - self.limits.max_prediction_s)
        if t <= start:
            return pose
        x, y, yaw = pose.x, pose.y, pose.yaw
        items = list(self._history)
        for i, (ti, cmd) in enumerate(items):
            t_next = items[i + 1][0] if i + 1 < len(items) else t
            a, b = max(ti, start), min(t_next, t)
            if b <= a:
                continue
            dt = b - a
            mid = yaw + 0.5 * cmd.wz * dt
            c, s = math.cos(mid), math.sin(mid)
            x += (cmd.vx * c - cmd.vy * s) * dt
            y += (cmd.vx * s + cmd.vy * c) * dt
            yaw = wrap(yaw + cmd.wz * dt)
        # Before the first recorded command (new goal or reset) the robot was not commanded: no motion added.
        return Pose2D(x, y, yaw)

    def _note_jump(self, pose: Pose2D, t: float):
        last = self._last_pose
        self._last_pose = pose
        if last is None or self._last_t is None:
            return
        dt = max(0.0, t - self._last_t)
        moved = math.hypot(pose.x - last.x, pose.y - last.y)
        expected = math.hypot(self._last.vx, self._last.vy) * dt
        if moved - expected > self.limits.jump_m:
            self.jumps += 1

    # -- control --------------------------------------------------------------------------------------------------
    def step(self, pose: Pose2D, t: float, pose_time: float | None = None) -> tuple[BodyCommand, bool]:
        lim = self.limits
        period = self._update_period(t)
        T = period if period is not None else 0.05
        self._note_jump(pose, t)
        pose_age = 0.0 if pose_time is None else max(0.0, t - pose_time)

        # Done / hold decisions use the measured pose; the command uses the predicted one.
        ex_m, ey_m, eyaw_m = self.errors(pose)
        dist_m = math.hypot(ex_m, ey_m)
        within = dist_m <= lim.pos_tolerance and abs(eyaw_m) <= lim.yaw_tolerance
        if not within and lim.relax_after_s > 0.0:
            # stalled just outside the tolerance: accept it after relax_after_s (see MotionLimits)
            if dist_m <= lim.relax_factor * lim.pos_tolerance and abs(eyaw_m) <= lim.relax_factor * lim.yaw_tolerance:
                if self._relaxed_since is None:
                    self._relaxed_since = t
                elif t - self._relaxed_since >= lim.relax_after_s:
                    within = True
                    if not self.holding:
                        self.relaxed_goals += 1
            else:
                self._relaxed_since = None
        elif within:
            self._relaxed_since = None
        if self.holding:
            # Leave the hold at once beyond the wide band; within it, only if the error stays out of tolerance
            # for hold_exit_s (a persistent offset, e.g. after a localisation fix, not estimate noise).
            if within:
                self._outside_since = None
            elif self._outside_since is None:
                self._outside_since = t
            far = dist_m > lim.hold_exit_factor * lim.pos_tolerance or abs(eyaw_m) > lim.hold_exit_factor * lim.yaw_tolerance
            if far or (self._outside_since is not None and t - self._outside_since >= lim.hold_exit_s):
                self.holding = False
                self.reached_since = None
                self._outside_since = None
        elif within:
            self.holding = True
            self._outside_since = None
        if self.holding:
            if self.reached_since is None:
                self.reached_since = t
            done = within and t - self.reached_since >= lim.settle_s
            return self._emit(BodyCommand(), t, done, T, dist_m, eyaw_m, pose_age)

        predicted = self.predict(pose, pose_time, t)
        ex, ey, eyaw = self.errors(predicted)
        dist = math.hypot(ex, ey)
        tau = T + lim.latency_s
        k_pos = min(lim.k_pos, lim.gain_period_product / T)
        k_yaw = min(lim.k_yaw, lim.gain_period_product / T)

        self._track_stall(t, dist_m, abs(eyaw_m))
        min_speed, min_turn = lim.min_speed * self.boost_v, lim.min_turn * self.boost_w
        # Heading.
        w = k_yaw * eyaw
        w = math.copysign(min(abs(w), lim.max_turn, braking_speed(abs(eyaw), lim.turn_accel, tau)), w)
        if abs(eyaw) > 0.5 * lim.yaw_tolerance:
            w = math.copysign(max(abs(w), min(min_turn, 0.5 * abs(eyaw) / T)), eyaw)
        else:
            w = 0.0
        # Translation.
        if self.rotate_first and abs(eyaw) > max(0.15, 3 * lim.yaw_tolerance):
            vx = vy = 0.0
        else:
            speed = min(lim.max_speed, k_pos * dist, braking_speed(dist, lim.accel, tau))
            if dist > 0.5 * lim.pos_tolerance:
                speed = max(speed, min(min_speed, 0.5 * dist / T))
            else:
                speed = 0.0
            vx, vy = (speed * ex / dist, speed * ey / dist) if dist > 1e-9 else (0.0, 0.0)
        # Stale pose: slow down rather than extrapolate further.
        if pose_age > lim.stale_pose_s:
            scale = max(0.0, 1.0 - (pose_age - lim.stale_pose_s) / lim.stale_pose_s)
            vx, vy, w = vx * scale, vy * scale, w * scale
        cmd = BodyCommand(vx, vy, w)
        self._limit_acceleration(cmd, t, T)
        self._limit_wheels(cmd)
        return self._emit(cmd, t, False, T, dist, eyaw, pose_age)

    def _track_stall(self, t, dist, ayaw):
        lim = self.limits
        if lim.breakaway_boost_max <= 1.0:
            return
        ref = self._stall_ref
        if ref is None:
            self._stall_ref = (t, dist, ayaw)
            return
        if t - ref[0] < lim.stall_s:
            return
        pos_out, yaw_out = dist > lim.pos_tolerance, ayaw > lim.yaw_tolerance
        pos_ok = ref[1] - dist >= lim.stall_progress_m
        yaw_ok = ref[2] - ayaw >= lim.stall_progress_rad
        for axis, out, progressed in (("v", pos_out, pos_ok), ("w", yaw_out, yaw_ok)):
            boost = self.boost_v if axis == "v" else self.boost_w
            if not out:
                boost = 1.0
            elif progressed:
                boost = max(1.0, boost / 1.25)
            else:
                boost = min(lim.breakaway_boost_max, boost * 1.5)
                self.stall_events += 1
            if axis == "v":
                self.boost_v = boost
            else:
                self.boost_w = boost
        self._stall_ref = (t, dist, ayaw)

    def _limit_acceleration(self, cmd: BodyCommand, t: float, period: float):
        # Relative to the previous command (zero after a reset): the first command of a goal is limited too.
        lim = self.limits
        dt = max(1e-3, min(0.25, t - self._last_t if self._last_t is not None else period))
        dvx, dvy = cmd.vx - self._last.vx, cmd.vy - self._last.vy
        dv = math.hypot(dvx, dvy)
        if dv > lim.accel * dt:
            s = lim.accel * dt / dv
            cmd.vx, cmd.vy = self._last.vx + dvx * s, self._last.vy + dvy * s
        dw = cmd.wz - self._last.wz
        if abs(dw) > lim.turn_accel * dt:
            cmd.wz = self._last.wz + math.copysign(lim.turn_accel * dt, dw)

    def _limit_wheels(self, cmd: BodyCommand):
        peak = abs(cmd.vx) + abs(cmd.vy) + self.limits.wheel_lever_m * abs(cmd.wz)
        if peak > MAX_LINEAR_M_S > 0.0:
            s = MAX_LINEAR_M_S / peak
            cmd.vx, cmd.vy, cmd.wz = cmd.vx * s, cmd.vy * s, cmd.wz * s

    def _emit(self, cmd, t, done, T, dist, eyaw, pose_age):
        if done:
            cmd = BodyCommand()
        self._last, self._last_t = cmd, t
        self._history.append((t, cmd))
        self.last_debug = {"period": T, "dist": dist, "eyaw": eyaw, "pose_age": pose_age, "holding": self.holding}
        return cmd, done

    def reset(self):
        self._last = BodyCommand()
        self._last_t = None
        self._history.clear()
        self._last_pose = None
        self.holding = False
        self._stall_ref = None
