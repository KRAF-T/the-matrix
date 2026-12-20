"""Fast whole-stack strategy: grip the bottom stone of a quarry stack and carry the three stones at once.

Built on ``full_match.FullMatchStrategy`` (routing, time guard, cycle skipping, return), with three changes:

* one job per cycle: the robot aligns on the stack, grips the **bottom** stone (level 1) and the stones resting on
  it ride along (simulator option ``physical_provisional.gripper.carry_stack``).  The stack is raised by a few
  millimetres only (``stack_lift_m``), carried, put down in the construction zone and released: a wall of three
  stones in one trip;
* faster motion between the work sites (``travel_speed_m_s``, 1.2 m/s by default) and while carrying
  (``carry_speed_m_s``).  The carrying acceleration stays below the friction limit of the stones riding on the
  gripped one (``carry_accel_m_s2`` vs ``stack_friction_mu`` * g in the simulator), otherwise they slide off;
* after the release the robot reverses straight out (the quarry it came from is empty, so nothing is in the way).

Alignment, the grasp itself and the final approach keep the precise, slow limits of the reference strategy.
Everything is in the team frame.  See docs/stack-match-strategy.md.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .field import GRIPPER_REACH_M, STONE_LEVEL_CENTER_Z, TABLE_X, TABLE_Y, quarry
from .full_match import FullMatchStrategy, Job, PlanConfig, _zone, zone_axis_yaw
from .geometry import Pose2D, wrap
from .navigation import _distance_field

FULL_STACK = 3


@dataclass
class StackPlanConfig(PlanConfig):
    cycles: list = field(default_factory=lambda: [
        # Outer stacks first: the observation pose of an outer quarry is ~0.17 m from the diagonal wall, so that
        # wall must not exist yet when the robot works there.
        {"quarry": "q_-1.080_back", "zone": "wall_back"},
        {"quarry": "q_-0.465_back", "zone": "wall_diag_back"},
        {"quarry": "q_-1.080_front", "zone": "wall_front"},
        {"quarry": "q_-0.465_front", "zone": "wall_diag_front"},
        {"quarry": "q_center_back", "zone": "wall_centre"},
    ])
    stone_cycle_s: float = 22.0          # budget for one whole stack (observe/align/grasp/transport/release)
    first_stone_extra_s: float = 0.0
    return_speed_m_s: float = 0.8
    travel_speed_m_s: float = 1.2
    travel_accel_m_s2: float = 2.5          # wheels: 70 rad/s^2 * 42 mm = 2.9 m/s^2
    travel_k_pos: float = 5.0               # reference 2.0: on 0.5-1 m legs the gain, not the speed, set the pace
    travel_turn_rad_s: float = 2.5
    travel_turn_accel_rad_s2: float = 6.0
    carry_speed_m_s: float = 1.2
    carry_accel_m_s2: float = 1.8           # stones on top slide above mu * g = 3.9 m/s^2; wheels with payload: 2.3
    carry_k_pos: float = 4.0
    carry_turn_rad_s: float = 1.5
    release_backoff_m: float = 0.20
    fast_followup: bool = False
    lift_tolerance_m: float = 0.002
    # Control-rate adaptation.  The gains and speeds above are tuned for the ~28 Hz (36 ms) loop of a single program; with
    # two programs and six rendered cameras on one machine the loop drops to ~8 Hz and the robot overshoots and
    # oscillates around every goal.  Above ``reference_period_s`` the position gain is held to
    # ``gain_period_product / period`` and the speed, acceleration and turn rate are scaled down by
    # ``reference_period_s / period`` (never below the reference strategy's own limits), and the minimum speed and
    # turn rate are reduced so that one loop period at that command stays within half the goal tolerance.
    # CONTROL-LOOP-STABILITY-001: the pose controller now bounds its gain by the measured period and brakes for the
    # delay itself, without lowering the maximum speeds, so this strategy-level adaptation (which did lower them)
    # is off by default.  Kept, with ``rate_adaptation: true``, to reproduce the earlier behaviour.
    rate_adaptation: bool = False
    reference_period_s: float = 0.075
    gain_period_product: float = 0.4
    robot_radius_m: float = 0.28         # planner inflation (a carried stack reaches 0.34 m ahead of the centre)
    turn_clearance_m: float = 0.40       # free radius needed to turn on the spot: open jaws or carried stack
    turn_search_m: float = 0.45          # how far to slide (heading kept) to find such a spot
    pose_margin_m: float = 0.20          # drop pose and its backoff pose: robot centre this far inside the table
    route_clear_radius_m: float = 0.10   # planner: free disc kept around start and goal (reference: 0.20)
    tight_speed_m_s: float = 0.5         # speed on a route planned with less than robot_radius_m of inflation


class StackMatchStrategy(FullMatchStrategy):
    def __init__(self, config, log, plan: StackPlanConfig | None = None):
        plan = plan or StackPlanConfig()
        super().__init__(config, log, plan)
        self.normal = replace(self.normal, max_speed=plan.travel_speed_m_s, accel=plan.travel_accel_m_s2,
                              max_turn=plan.travel_turn_rad_s, turn_accel=plan.travel_turn_accel_rad_s2,
                              k_pos=plan.travel_k_pos)
        self.carry = replace(self.carry, max_speed=plan.carry_speed_m_s, accel=plan.carry_accel_m_s2,
                             max_turn=plan.carry_turn_rad_s, k_pos=plan.carry_k_pos)
        self.result.update({"stacks_placed": 0, "stack_levels_seen": []})
        self._counted_release = None
        self._turn = None
        self._route_tight = False

    # -- plan: one job (the whole stack) per cycle -----------------------------------------------
    def _build_jobs(self):
        return [Job(ci, c["quarry"], c["zone"], 1, True, self.drop_pose(c["quarry"], c["zone"]))
                for ci, c in enumerate(self.plan.cycles)]

    def _grip_bottom(self, ctx):
        seen = self.target.get("level")
        self.result["stack_levels_seen"].append(seen)
        self.target["stack_top_level"] = seen
        self.target["level"] = 1
        self.target["center"] = [self.target["center"][0], self.target["center"][1], STONE_LEVEL_CENTER_Z[0]]
        self.log("stack_target", t=ctx.t, quarry=self.target.get("quarry"), top_level=seen)
        ctx.gripper.issue("level1", ctx.t)

    # -- states --------------------------------------------------------------------------------
    def state_target_selection(self, ctx):
        cmd = super().state_target_selection(ctx)
        if self.state == "APPROACH" and self.target and self.target.get("level") != 1:
            self._grip_bottom(ctx)
        return cmd

    def _relative_stone(self, ctx):
        """The stack top is what the camera measures (its side tag); the stones are stacked on one vertical, so its
        centre is also the bottom stone's.  Report level 1 so that the alignment puts the jaws at the bottom."""
        est = super()._relative_stone(ctx)
        if est is not None:
            est = dict(est)
            est["top_level"] = 1
        return est

    def state_lift(self, ctx):
        """With a carried stack the simulator raises the payload by ``stack_lift_m`` only, so the reference check
        (height of the clearance position) does not apply: wait until the jaws reach the height they were sent to."""
        if self.substep == 0:
            ctx.gripper.issue("lift", ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        fb = ctx.gripper.robot.gripper_feedback()
        a = ctx.gripper.action
        if fb is None or ctx.t - a.issued_at < 0.1:
            return None
        if fb.status in ("levage bloqué", "mors bloqués") and ctx.t - a.issued_at > 0.3:
            a.done, a.success, a.detail = True, False, fb.status
            self.fail(ctx.t, "lift", fb.status)
            return None
        if abs(fb.height_m - fb.target_height_m) <= self.plan.lift_tolerance_m:
            a.done, a.success, a.detail = True, True, fb.status
            self.log("stack_lifted", t=ctx.t, height=fb.height_m, status=fb.status)
            self.transition("TRANSPORT", ctx.t, f"payload raised to {fb.height_m:.3f} m ({fb.status})")
            return None
        if ctx.t - a.issued_at > a.timeout_s:
            a.done, a.success, a.detail = True, False, f"timeout ({fb.status})"
            self.fail(ctx.t, "lift", a.detail)
        return None

    def state_transport(self, ctx):
        if self.substep == 40:          # safe turn towards the drop heading, stack in the jaws
            fb = ctx.gripper.robot.gripper_feedback()
            if fb is not None and not fb.holding and self.cfg.grasp_policy == "simulated_holding":
                self.fail(ctx.t, "grasp", "stone lost during transport (holding feedback)")
                return None
            cmd, done = self._turn_step(ctx, self.carry)
            if done:
                self.substep = 2
                self.ctrl.goal = None
            return cmd
        cmd = super().state_transport(ctx)
        q = self.job.quarry if self.job else None
        if q and 0 < self.taken.get(q, 0) < FULL_STACK:
            self.taken[q] = FULL_STACK          # the whole stack left the quarry: no longer an obstacle
        if self.state == "TRANSPORT" and self.substep == 4:
            self._plan_turn(ctx, self.job.drop_pose.yaw, "transport")
            self.substep = 40
        return cmd

    def state_release(self, ctx):
        if self.substep < 3:
            cmd = super().state_release(ctx)
            if self.substep == 3 and self._counted_release != self.job_i:
                self._counted_release = self.job_i
                levels = (self.target or {}).get("stack_top_level") or FULL_STACK
                self.result["stacks_placed"] += 1
                self.result["stones_placed"] += max(0, int(levels) - 1)
            return cmd
        if self.substep == 3:
            # Reverse straight out: the open jaws slide off the stone ends, and the quarry behind is empty.
            cmd, done = self.goto(ctx, self.backoff_goal, replace(self.precise, pos_tolerance=0.02, settle_s=0.0))
            if done:
                self._plan_turn(ctx, self._next_heading(ctx), "after release")
                self.substep = 30
            return cmd
        cmd, done = self._turn_step(ctx, self.normal)
        if done:
            self._next_job(ctx)
        return cmd

    def state_return(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("open", ctx.t)       # free the jaws (no-op if already open)
            self._plan_turn(ctx, self.cfg.arrival_pose[2], "return")
            self.substep = 10
        elif ctx.gripper.action is not None and not ctx.gripper.action.done:
            ctx.gripper.poll(ctx.t)
        if self.substep == 10:
            cmd, done = self._turn_step(ctx, self.normal)
            if not done:
                return cmd
            self.substep = 2                       # FullMatchStrategy: drive to the arrival pose
            self.ctrl.goal = None
        return super().state_return(ctx)

    # -- control-rate adaptation -------------------------------------------------------------------------------------
    def supervise(self, ctx, proposed):
        last = getattr(self, "_tick_t", None)
        if last is not None and 0.0 < ctx.t - last < 0.5:
            dt = ctx.t - last
            self._period = dt if getattr(self, "_period", None) is None else 0.9 * self._period + 0.1 * dt
        self._tick_t = ctx.t
        return super().supervise(ctx, proposed)

    def _rate_limited(self, limits):
        period = getattr(self, "_period", None)
        if not self.plan.rate_adaptation or period is None or period <= self.plan.reference_period_s:
            return limits
        s = self.plan.reference_period_s / period
        out = replace(limits,
                      k_pos=min(limits.k_pos, self.plan.gain_period_product / period),
                      k_yaw=min(limits.k_yaw, self.plan.gain_period_product / period),
                      max_speed=min(limits.max_speed, max(0.35, self.plan.travel_speed_m_s * s)),
                      accel=min(limits.accel, max(0.5, self.plan.travel_accel_m_s2 * s)),
                      max_turn=min(limits.max_turn, max(1.2, self.plan.travel_turn_rad_s * s)),
                      # the smallest command must not jump across the tolerance band in one loop period
                      min_speed=min(limits.min_speed, 0.5 * limits.pos_tolerance / period),
                      min_turn=min(limits.min_turn, 0.5 * limits.yaw_tolerance / period))
        if not getattr(self, "_rate_logged", False) and out != limits:
            self._rate_logged = True
            self.log("rate_adapted", period=period, k_pos=out.k_pos, max_speed=out.max_speed, accel=out.accel)
        return out

    def goto(self, ctx, goal, limits=None, rotate_first=False):
        limits = self._rate_limited(limits or self.normal)
        cmd = super().goto(ctx, goal, limits, rotate_first)
        if self.ctrl.goal == goal:
            self.ctrl.limits = limits          # the controller only takes new limits with a new goal
        return cmd

    # -- routing: never cut through a wall ---------------------------------------------------------------------------
    def _plan_route(self, ctx, goal, tracks):
        """Reference planner with a smaller free disc around start and goal (0.20 m let paths graze the walls just
        built).  When no path exists at the full inflation, narrower ones are tried (the passage between the two
        diagonal walls towards the throne room is ~0.55 m wide) and the route is then driven slowly; never a straight
        line through the obstacles unless nothing else exists."""
        p = ctx.estimate.pose
        from .navigation import Disc
        obstacles = self._static_obstacles() + [Disc(t.x, t.y, t.radius + self.plan.track_clearance_m) for t in tracks]
        for radius in (self.plan.robot_radius_m, 0.24, 0.215):
            pts = self.planner.plan((p.x, p.y), (goal.x, goal.y), obstacles, radius=radius,
                                    border_margin=self.plan.border_margin_m, clear_radius=self.plan.route_clear_radius_m)
            if pts is not None:
                self._route_tight = radius < self.plan.robot_radius_m
                if self._route_tight:
                    self.log("route_tight", t=ctx.t, radius=radius, goal=goal.as_list())
                return pts
        self._route_tight = True
        self.log("route_failed", t=ctx.t, start=[p.x, p.y], goal=goal.as_list())
        return [(goal.x, goal.y)]

    def _route_step(self, ctx, goal, limits):
        if self._route_tight:
            limits = replace(limits, max_speed=min(limits.max_speed, self.plan.tight_speed_m_s))
        return super()._route_step(ctx, goal, limits)

    # -- turning safely ----------------------------------------------------------------------------
    # The open jaws (and a carried stack) sweep ~0.37 m around the robot centre.  Turning next to a wall just built,
    # a quarry stack or the table border catches them and knocks the stones over.  So every large heading change is
    # done on the spot, at a point with that much free space, reached by sliding with the heading unchanged.
    def _clearance(self, x, y):
        obs = self._static_obstacles()
        d = float(_distance_field(np.array([[x]]), np.array([[y]]), obs)[0, 0]) if obs else 9.0
        border = min(x - TABLE_X[0], TABLE_X[1] - x, y - TABLE_Y[0], TABLE_Y[1] - y)
        return min(d, border)

    def _turning_point(self, pose):
        need = self.plan.turn_clearance_m
        if self._clearance(pose.x, pose.y) >= need:
            return pose.x, pose.y
        hx, hy = math.cos(pose.yaw), math.sin(pose.yaw)
        best = None
        for r in np.arange(0.05, self.plan.turn_search_m + 1e-9, 0.05):
            for k in range(24):
                a = 2 * math.pi * k / 24
                mx, my = r * math.cos(a), r * math.sin(a)
                if mx * hx + my * hy > 0.2 * r:          # never slide towards the jaws
                    continue
                x, y = pose.x + mx, pose.y + my
                c = self._clearance(x, y)
                # the slide itself must stay clear of the chassis
                path_ok = all(self._clearance(pose.x + f * mx, pose.y + f * my) >= 0.16 for f in (0.25, 0.5, 0.75))
                if c >= need and path_ok:
                    return x, y
                if path_ok and (best is None or c > best[0]):
                    best = (c, x, y)
            if best is not None and r >= self.plan.turn_search_m - 1e-9:
                break
        return (best[1], best[2]) if best else (pose.x, pose.y)

    def _plan_turn(self, ctx, yaw, reason):
        p = ctx.estimate.pose
        if abs(wrap(yaw - p.yaw)) < 0.15:
            self._turn = None
            return
        x, y = self._turning_point(p)
        self._turn = {"pts": [Pose2D(x, y, p.yaw), Pose2D(x, y, wrap(yaw))], "i": 0}
        self.ctrl.goal = None
        self.log("safe_turn", t=ctx.t, reason=reason, at=[x, y], from_yaw=p.yaw, to_yaw=wrap(yaw),
                 clearance=self._clearance(x, y))

    def _turn_step(self, ctx, limits):
        """Returns (command, done)."""
        tr = self._turn
        if tr is None:
            return None, True
        goal = tr["pts"][tr["i"]]
        lim = replace(limits, pos_tolerance=max(limits.pos_tolerance, 0.015), yaw_tolerance=max(limits.yaw_tolerance, 0.03),
                      settle_s=0.0)
        cmd, done = FullMatchStrategy.goto(self, ctx, goal, lim)
        if done:
            tr["i"] += 1
            self.ctrl.goal = None
            if tr["i"] >= len(tr["pts"]):
                self._turn = None
                return None, True
        return cmd, False

    def _next_heading(self, ctx):
        j = self.job_i + 1
        if j < len(self.jobs) and self._can_start(ctx, self.jobs[j]):
            return self._approach_yaw(quarry(self.jobs[j].quarry))
        return self.cfg.arrival_pose[2]

    # -- drop pose: both sides of the zone, keep only those the robot can back away from ------------------------------
    def drop_pose(self, qname, zname):
        z = _zone(zname)
        ref = self.pick_pose(qname)
        m, b = self.plan.pose_margin_m, self.plan.release_backoff_m
        best = None
        for facing in (zone_axis_yaw(z) + math.pi / 2, zone_axis_yaw(z) - math.pi / 2):
            pose = Pose2D(z.center[0] - math.cos(facing) * GRIPPER_REACH_M, z.center[1] - math.sin(facing) * GRIPPER_REACH_M,
                          wrap(facing))
            back = (pose.x - math.cos(facing) * b, pose.y - math.sin(facing) * b)
            inside = all(TABLE_X[0] + m <= px <= TABLE_X[1] - m and TABLE_Y[0] + m <= py <= TABLE_Y[1] - m
                         for px, py in ((pose.x, pose.y), back))
            d = math.hypot(pose.x - ref.x, pose.y - ref.y) + (0.0 if inside else 100.0)
            if best is None or d < best[0]:
                best = (d, pose)
        return best[1]
