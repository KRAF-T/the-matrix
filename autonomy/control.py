"""Closed-loop motion on the estimated pose (holonomic mecanum base).

The controller maps a world-frame pose error to a robot-frame body velocity,
with per-axis speed limits, a deceleration profile near the target
(``v <= sqrt(2 a d)``) and a slow final approach.  Commands are normalised to the
simulator bridge (forward/right in units of 0.35 m/s, turn in units of 1.6 rad/s).
"""
from __future__ import annotations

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


class PoseController:
    """Drive to a goal pose; ``rotate_first`` turns before translating."""

    def __init__(self, limits: MotionLimits | None = None):
        self.limits = limits or MotionLimits()
        self.goal: Pose2D | None = None
        self.rotate_first = False
        self.reached_since: float | None = None
        self._last = BodyCommand()
        self._last_t: float | None = None

    def set_goal(self, goal: Pose2D, rotate_first=False, limits: MotionLimits | None = None):
        self.goal = goal
        self.rotate_first = rotate_first
        if limits is not None:
            self.limits = limits
        self.reached_since = None

    def errors(self, pose: Pose2D):
        g = self.goal
        ex, ey = pose.to_local(g.x, g.y)
        return ex, ey, wrap(g.yaw - pose.yaw)

    def step(self, pose: Pose2D, t: float) -> tuple[BodyCommand, bool]:
        lim = self.limits
        ex, ey, eyaw = self.errors(pose)
        dist = math.hypot(ex, ey)
        within = dist <= lim.pos_tolerance and abs(eyaw) <= lim.yaw_tolerance
        if within:
            if self.reached_since is None:
                self.reached_since = t
            if t - self.reached_since >= lim.settle_s:
                self._last = BodyCommand()
                return BodyCommand(), True
        else:
            self.reached_since = None
        # Heading command.
        w = lim.k_yaw * eyaw
        w = math.copysign(min(abs(w), lim.max_turn, math.sqrt(2 * lim.turn_accel * abs(eyaw))), w)
        if abs(eyaw) > lim.yaw_tolerance * 0.5:
            w = math.copysign(max(abs(w), lim.min_turn), w)
        else:
            w = 0.0 if abs(eyaw) < lim.yaw_tolerance * 0.25 else w
        # Translation command.
        if self.rotate_first and abs(eyaw) > max(0.15, 3 * lim.yaw_tolerance):
            vx = vy = 0.0
        else:
            speed = min(lim.max_speed, lim.k_pos * dist, math.sqrt(2 * lim.accel * dist))
            if dist > lim.pos_tolerance * 0.5:
                speed = max(speed, lim.min_speed)
            else:
                speed = 0.0
            vx, vy = (speed * ex / dist, speed * ey / dist) if dist > 1e-9 else (0.0, 0.0)
        cmd = BodyCommand(vx, vy, w)
        # Acceleration limit on the command itself (keeps wheel saturation scaling sane).
        if self._last_t is not None:
            dt = max(1e-3, min(0.1, t - self._last_t))
            dv = lim.accel * dt
            cmd.vx = self._last.vx + max(-dv, min(dv, cmd.vx - self._last.vx))
            cmd.vy = self._last.vy + max(-dv, min(dv, cmd.vy - self._last.vy))
        self._last, self._last_t = cmd, t
        return cmd, False

    def reset(self):
        self._last = BodyCommand()
        self._last_t = None
