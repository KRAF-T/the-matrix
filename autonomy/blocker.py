"""Scripted blocking opponent for robustness scenarios (MATCH-COORDINATION-001).

Drives through a list of waypoints (team frame, with start times) and then parks for the rest of the match.  It uses the
same sensing and control stack as the reference program, so it is a physical robot like any other: it is not a ground
truth shortcut.  The LiDAR hold of the reference supervisor is kept but never gives up (a blocker waits, it does not
retreat).  Configuration (``blocker`` section of a run configuration)::

    {"waypoints": [{"t": 15.0, "x": 0.45, "y": 0.5, "yaw": 0.0}, ...]}
"""
from __future__ import annotations

import math
from dataclasses import replace

from .geometry import Pose2D
from .strategy import MatchStrategy


class BlockerStrategy(MatchStrategy):
    def __init__(self, config, log, waypoints):
        super().__init__(config, log)
        self.waypoints = [dict(w) for w in waypoints]
        self.index = 0
        self.result.update({"waypoints_reached": 0})

    def _hold(self, ctx, kind, detail, abort_after, abort_state):
        return super()._hold(ctx, kind, detail, 1e9, abort_state)      # wait, never retreat

    def state_departure(self, ctx):
        if self.index >= len(self.waypoints):
            self.transition("SAFE_STOP", ctx.t, "parked")
            return None
        w = self.waypoints[self.index]
        if ctx.t < w.get("t", 0.0):
            return None
        goal = Pose2D(w["x"], w["y"], w.get("yaw", math.pi / 2))
        limits = replace(self.normal, max_speed=w.get("speed", 0.35), pos_tolerance=0.05, yaw_tolerance=0.2, settle_s=0.0)
        cmd, done = self.goto(ctx, goal, limits)
        if done:
            self.index += 1
            self.result["waypoints_reached"] += 1
            self.ctrl.goal = None
        return cmd
