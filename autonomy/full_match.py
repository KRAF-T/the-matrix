"""Full-match strategy: several stone cycles, wall building, routed motion and time-guarded return.

Extends the single-stone reference FSM (``strategy.MatchStrategy``) with

* a plan made of *cycles*: take ``stones`` stones from one quarry and stack them, one per level, in one
  construction zone (a wall is worth 5 points on top of 1 point per stone);
* planned motion (``navigation.GridPlanner``) around the quarry stacks, the stones already placed and the
  opponent tracks seen by the LiDAR (which cannot see stones: their height is below the beam);
* a time guard: a new stone is only started if it can be dropped and the robot can be back in the throne
  room before ``start_deadline_s``;
* failure recovery: a cycle whose perception/grasp fails is abandoned and the next cycle is started.

Everything is written in the team frame, so the same plan is played by both teams.  See
docs/full-match-strategy.md.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .control import BodyCommand
from .field import (GRIPPER_REACH_M, QUARRIES, STONE_LENGTH, STONE_LEVEL_CENTER_Z, STONE_WIDTH,
                    YELLOW_CONSTRUCTION_ZONES, YELLOW_START_POSE, YELLOW_THRONE_ROOM, quarry, robot_footprint)
from .geometry import Pose2D, wrap
from .navigation import Disc, GridPlanner, Rect, path_length
from .strategy import Context, MatchStrategy, StrategyConfig

ROUTED_STATES = ("TARGET_SELECTION", "TRANSPORT", "RETURN")
JOB_STATES = ("TARGET_SELECTION", "APPROACH", "ALIGNMENT", "GRASP")


@dataclass
class PlanConfig:
    cycles: list = field(default_factory=lambda: [
        {"quarry": "q_-0.465_back", "zone": "wall_diag_back", "stones": 3},
        {"quarry": "q_-0.465_front", "zone": "wall_diag_front", "stones": 3},
    ])
    stone_cycle_s: float = 18.0          # budget for one stone (observe/align/grasp/transport/release)
    first_stone_extra_s: float = 6.0     # extra travel for the first stone of a cycle
    return_speed_m_s: float = 0.22
    return_fixed_s: float = 3.0
    start_deadline_s: float = 96.0       # no new stone unless projected arrival is before this
    robot_radius_m: float = 0.22
    border_margin_m: float = 0.17
    carry_speed_m_s: float = 0.25
    carry_turn_rad_s: float = 1.2
    release_backoff_m: float = 0.12
    max_job_skips: int = 2
    replan_period_s: float = 0.4
    track_clearance_m: float = 0.15
    fast_followup: bool = True           # next stone of the same stack: skip the long-range observation


@dataclass
class Job:
    cycle: int
    quarry: str
    zone: str
    drop_level: int          # 1..3: stone number in the wall
    first_of_cycle: bool
    drop_pose: Pose2D


def _zone(name):
    return next(z for z in YELLOW_CONSTRUCTION_ZONES if z.name == name)


def zone_axis_yaw(zone):
    p = zone.polygon
    return math.atan2(p[0][1] - p[1][1], p[0][0] - p[1][0])


class FullMatchStrategy(MatchStrategy):
    def __init__(self, config: StrategyConfig, log, plan: PlanConfig | None = None):
        super().__init__(config, log)
        self.plan = plan or PlanConfig()
        self.planner = GridPlanner()
        self.jobs = self._build_jobs()
        self.job_i = 0
        self.job = None
        self.skips = 0
        self.taken = {}                 # quarry name -> stones removed
        self.micro_tries = {}           # job index -> sideways grasp nudges used
        self.built = []                 # (x, y, yaw) of stones we placed
        self._route = None
        self._pending_open = False
        self.result.update({"placements": [], "stones_placed": 0, "skipped_cycles": 0, "replans": 0, "jobs": len(self.jobs)})
        self.carry = replace(self.carry, max_speed=self.plan.carry_speed_m_s, max_turn=self.plan.carry_turn_rad_s)
        self._start_job()

    # -- plan geometry ---------------------------------------------------------------------
    def _approach_yaw(self, q):
        """Robot yaw when facing the stack from the side that is inside the table and nearest the throne."""
        n_yaw = q.long_axis_yaw + math.pi / 2
        best = None
        for cand in (n_yaw, n_yaw + math.pi):          # cand: direction stone -> robot
            sx = q.center[0] + math.cos(cand) * self.cfg.observe_distance_m
            sy = q.center[1] + math.sin(cand) * self.cfg.observe_distance_m
            if abs(sx) > 0.85 or abs(sy) > 1.35:
                continue
            d = math.hypot(sx - YELLOW_START_POSE.x, sy - YELLOW_START_POSE.y)
            if best is None or d < best[0]:
                best = (d, cand)
        cand = best[1] if best else n_yaw
        return wrap(cand + math.pi)

    def pick_pose(self, qname):
        q = quarry(qname)
        yaw = self._approach_yaw(q)
        return Pose2D(q.center[0] - math.cos(yaw) * GRIPPER_REACH_M, q.center[1] - math.sin(yaw) * GRIPPER_REACH_M, yaw)

    def drop_pose(self, qname, zname):
        z = _zone(zname)
        ref = self.pick_pose(qname)
        best = None
        for facing in (zone_axis_yaw(z) + math.pi / 2, zone_axis_yaw(z) - math.pi / 2):
            pose = Pose2D(z.center[0] - math.cos(facing) * GRIPPER_REACH_M, z.center[1] - math.sin(facing) * GRIPPER_REACH_M,
                          wrap(facing))
            d = math.hypot(pose.x - ref.x, pose.y - ref.y)
            if best is None or d < best[0]:
                best = (d, pose)
        return best[1]

    def _build_jobs(self):
        jobs = []
        for ci, c in enumerate(self.plan.cycles):
            drop = self.drop_pose(c["quarry"], c["zone"])
            for k in range(1, int(c.get("stones", 3)) + 1):
                jobs.append(Job(ci, c["quarry"], c["zone"], k, k == 1, drop))
        return jobs

    def _start_job(self):
        self.job = self.jobs[self.job_i] if self.job_i < len(self.jobs) else None
        if self.job is None:
            return
        self.cfg.quarries = [self.job.quarry]
        self.quarry_index = 0
        self.observation_retry = 0
        self.align_iter = 0
        self.grasp_attempts = 0
        self.target = None
        self.blind_since = None
        self._route = None

    # -- obstacles and routing -----------------------------------------------------------------
    def _static_obstacles(self):
        obs = []
        for q in QUARRIES:
            if self.taken.get(q.name, 0) >= 3:
                continue
            obs.append(Rect(q.center[0], q.center[1], STONE_LENGTH, STONE_WIDTH, q.long_axis_yaw))
        for x, y, yaw in self.built:
            obs.append(Rect(x, y, STONE_LENGTH, STONE_WIDTH, yaw))
        return obs

    def _tracks_near(self, ctx, pts, start, reach=0.5):
        near = []
        for tr in ctx.lidar.confirmed():
            poly = [start] + list(pts)
            dmin = min(_seg_dist((tr.x, tr.y), poly[i], poly[i + 1]) for i in range(len(poly) - 1)) if len(poly) > 1 else 9.0
            if dmin < tr.radius + self.plan.track_clearance_m + reach:
                near.append(tr)
        return near

    def _plan_route(self, ctx, goal, tracks):
        p = ctx.estimate.pose
        obstacles = self._static_obstacles() + [Disc(t.x, t.y, t.radius + self.plan.track_clearance_m) for t in tracks]
        pts = self.planner.plan((p.x, p.y), (goal.x, goal.y), obstacles, radius=self.plan.robot_radius_m,
                                border_margin=self.plan.border_margin_m)
        return pts if pts is not None else [(goal.x, goal.y)]

    def goto(self, ctx, goal, limits=None, rotate_first=False):
        p = ctx.estimate.pose
        if self.state in ROUTED_STATES and math.hypot(goal.x - p.x, goal.y - p.y) > 0.35:
            return self._route_step(ctx, goal, limits or self.normal)
        self._route = None
        return super().goto(ctx, goal, limits, rotate_first)

    def _route_step(self, ctx, goal, limits):
        p = ctx.estimate.pose
        r = self._route
        if r is not None and r["goal"] == goal and ctx.t - r["t"] > self.plan.replan_period_s:
            remaining = r["pts"][r["i"]:]
            near = self._tracks_near(ctx, remaining, (p.x, p.y))
            key = frozenset((round(t.x, 1), round(t.y, 1)) for t in near)
            if key != r["dyn"]:
                self.log("replan", t=ctx.t, reason="track" if near else "clear", tracks=[t.to_dict() for t in near])
                self.result["replans"] += 1
                r = None
        if r is None or r["goal"] != goal:
            near = self._tracks_near(ctx, [(goal.x, goal.y)], (p.x, p.y))
            pts = self._plan_route(ctx, goal, near)
            r = self._route = {"goal": goal, "pts": pts, "i": 0, "t": ctx.t,
                               "dyn": frozenset((round(t.x, 1), round(t.y, 1)) for t in near)}
            self.log("route", t=ctx.t, state=self.state, start=[p.x, p.y], goal=goal.as_list(), waypoints=[list(w) for w in pts],
                     length=path_length((p.x, p.y), pts))
        while True:
            last = r["i"] >= len(r["pts"]) - 1
            wp = goal if last else Pose2D(r["pts"][r["i"]][0], r["pts"][r["i"]][1], goal.yaw)
            lim = limits if last else replace(limits, pos_tolerance=0.07, settle_s=0.0, yaw_tolerance=10.0)
            cmd, done = MatchStrategy.goto(self, ctx, wp, lim)
            if done and not last:
                r["i"] += 1
                continue
            return cmd, done

    # -- time guard ----------------------------------------------------------------------------
    def _return_estimate(self, pose):
        a = self.cfg.arrival_pose
        d = math.hypot(a[0] - pose.x, a[1] - pose.y) * 1.35
        return d / self.plan.return_speed_m_s + self.plan.return_fixed_s

    def _job_estimate(self, job):
        return self.plan.stone_cycle_s + (self.plan.first_stone_extra_s if job.first_of_cycle else 0.0)

    def _can_start(self, ctx, job):
        end = ctx.t + self._job_estimate(job)
        ok = end + self._return_estimate(job.drop_pose) <= self.plan.start_deadline_s
        self.log("time_guard", t=ctx.t, job=self.job_i, projected_drop=end, ok=ok)
        return ok

    def _relative_stone(self, ctx):
        """Side-face estimate; for the last stone of a stack (level 1) only its top tag is visible from the
        standoff, so fall back on the top-tag position (reliable) and the stack normal from the map."""
        est = super()._relative_stone(ctx)
        if est is not None or not self.target or self.target.get("level") != 1:
            return est
        expect = ctx.estimate.pose.to_local(*self.target["center"][:2])
        top = [o for o in self.buffer if o.face == "top" and math.hypot(o.center[0] - expect[0], o.center[1] - expect[1]) < 0.12]
        if len(top) < 3:
            return None
        c = np.median(np.array([o.center for o in top]), axis=0)
        if math.hypot(c[0] - expect[0], c[1] - expect[1]) < 0.03:
            # the top tag only confirms the stone is there (its centre is biased by a few mm): use the position
            # measured on the stack with the side tag of the previous stone
            c = np.array([expect[0], expect[1], c[2]])
        p = ctx.estimate.pose
        nw = self.target["normal"]
        n = np.array([math.cos(p.yaw) * nw[0] + math.sin(p.yaw) * nw[1], -math.sin(p.yaw) * nw[0] + math.cos(p.yaw) * nw[1], 0.0])
        spread = float(np.max(np.linalg.norm(np.array([o.center for o in top]) - c, axis=1)))
        return {"center": c, "long_axis_yaw": 0.0, "normal": n, "count": len(top), "spread_m": spread, "level": 1,
                "top_level": 1, "source": "top-tag"}

    # -- supervision hooks ---------------------------------------------------------------------
    def step(self, ctx: Context) -> BodyCommand:
        if self._pending_open:
            ctx.gripper.issue("open", ctx.t)
            self._pending_open = False
        return super().step(ctx)

    def fail(self, t, kind, detail, next_state="RETURN"):
        if (self.state in JOB_STATES and next_state == "RETURN" and kind in ("perception", "alignment", "grasp", "timeout")
                and self.skips < self.plan.max_job_skips):
            nxt = next((i for i, j in enumerate(self.jobs) if j.cycle > self.job.cycle), None)
            if nxt is not None and t + self._job_estimate(self.jobs[nxt]) + self._return_estimate(self.jobs[nxt].drop_pose) \
                    <= self.plan.start_deadline_s:
                failure = {"t": t, "state": self.state, "kind": kind, "detail": detail}
                self.log("failure", **failure)
                if self.result["first_failure"] is None:
                    self.result["first_failure"] = failure
                self.skips += 1
                self.result["skipped_cycles"] += 1
                self.log("cycle_skipped", t=t, cycle=self.job.cycle, next_job=nxt, reason=f"{kind}: {detail}")
                self.job_i = nxt
                self._start_job()
                self._pending_open = True
                self.transition("TARGET_SELECTION", t, f"cycle skipped ({kind})")
                return
        super().fail(t, kind, detail, next_state)

    # -- states --------------------------------------------------------------------------------
    def state_departure(self, ctx):
        s = YELLOW_START_POSE
        back = Pose2D(s.x - math.cos(s.yaw) * self.cfg.departure_backoff_m, s.y - math.sin(s.yaw) * self.cfg.departure_backoff_m, s.yaw)
        lim = replace(self.normal, pos_tolerance=0.03, yaw_tolerance=0.4, settle_s=0.0)
        cmd, done = MatchStrategy.goto(self, ctx, back, lim)
        if done:
            self.transition("TARGET_SELECTION", ctx.t, "backed out of the throne room")
        return cmd

    def state_lift(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("lift", ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        a = ctx.gripper.poll(ctx.t)
        if a is None or not a.done:
            return None
        if a.success:
            self.transition("TRANSPORT", ctx.t, "stone lifted")
            return None
        # jaws touching the stone ends (a few mm of lateral error): release, back off and align again
        self.retry("lift")
        if self.grasp_attempts >= self.cfg.max_grasp_attempts:
            self.fail(ctx.t, "lift", a.detail)
            return None
        ctx.gripper.issue("open", ctx.t)
        self.align_iter = 0
        self.transition("ALIGNMENT", ctx.t, f"lift retry ({a.detail})")
        self.substep = 3
        return None

    def state_approach(self, ctx):
        """Follow-up approach from the drop pose.  The raised jaws sweep 0.34 m around the base: turning next to the
        wall hits the stones just placed, turning next to the quarry hits its stack.  So: slide (heading kept) to a
        turning point between the two, turn there, then slide in to the alignment standoff."""
        cfg = self.cfg
        goal = self._standoff(self.target["center"], self.target["normal"], cfg.align_distance_m)
        p = ctx.estimate.pose
        if self.substep == 0:
            if abs(math.remainder(goal.yaw - p.yaw, 2 * math.pi)) < 0.35:
                self.substep = 2
                ctx.gripper.issue(f"level{self.target['level']}", ctx.t)
            else:
                cx = self.target["center"][0]
                self.turn_pt = (cx - math.copysign(0.37, cx), 0.34)
                self.substep = 3
                self.ctrl.goal = None
        if self.substep == 3:
            cmd, done = self.goto(ctx, Pose2D(self.turn_pt[0], self.turn_pt[1], p.yaw if self.ctrl.goal is None else self.ctrl.goal.yaw), self.normal)
            if done:
                self.substep = 4
                self.ctrl.goal = None
            return cmd
        if self.substep == 4:
            cmd, done = self.goto(ctx, Pose2D(self.turn_pt[0], self.turn_pt[1], goal.yaw), self.normal)
            if done:
                self.substep = 2
                self.ctrl.goal = None
                ctx.gripper.issue(f"level{self.target['level']}", ctx.t)
            return cmd
        return super().state_approach(ctx)

    def state_grasp(self, ctx):
        """Closing the jaws is blocked when the stone sits a few mm off the axis (one jaw lands on its end).  Rather
        than backing off and re-measuring (~9 s), re-open and nudge the base sideways, +3 mm then -3 mm."""
        if self.substep in (5, 6):
            a = ctx.gripper.poll(ctx.t)
            if a is not None and not a.done:
                return None
            p = ctx.estimate.pose
            if self.substep == 5:
                dy = self.micro_shift
                self.micro_goal = Pose2D(p.x - math.sin(p.yaw) * dy, p.y + math.cos(p.yaw) * dy, p.yaw)
                self.substep = 6
                self.ctrl.goal = None
            cmd, done = self.goto(ctx, self.micro_goal, self.slow)
            if done:
                self.substep = 0
                self.grasp_attempts -= 1      # the nudge is not a full attempt
                self.ctrl.goal = None
            return cmd
        if self.substep == 1:
            a = ctx.gripper.poll(ctx.t)
            if a is not None and a.done and not a.success and "bloqu" in (a.detail or ""):
                tries = self.micro_tries.get(self.job_i, 0)
                if tries < 2:
                    self.micro_tries[self.job_i] = tries + 1
                    self.micro_shift = 0.003 if tries == 0 else -0.006
                    self.log("grasp_nudge", t=ctx.t, shift=self.micro_shift, detail=a.detail)
                    ctx.gripper.issue("open", ctx.t)
                    self.substep = 5
                    return None
        return super().state_grasp(ctx)

    def state_transport(self, ctx):
        fb = ctx.gripper.robot.gripper_feedback()
        if fb is not None and not fb.holding and self.cfg.grasp_policy == "simulated_holding":
            self.fail(ctx.t, "grasp", "stone lost during transport (holding feedback)")
            return None
        if self.substep == 0:      # back away from the stack along the approach normal
            goal = self._standoff(self.target["center"], self.target["normal"], self.cfg.backoff_distance_m)
            cmd, done = self.goto(ctx, goal, self.carry)
            if done:
                self.taken[self.job.quarry] = self.taken.get(self.job.quarry, 0) + 1
                if self.cfg.grasp_policy == "jaw_and_vision":
                    self.substep, self.window_start, self.buffer = 1, ctx.t + 0.1, []
                else:
                    self.substep = 4
                    self.ctrl.goal = None
                    pp = ctx.estimate.pose
                    self.rot_goal = Pose2D(pp.x, pp.y, self.job.drop_pose.yaw)
            return cmd
        if self.substep == 4:
            # rotate on the spot, far from the stack and the stones already placed: at the drop pose the chassis
            # corners reach within 1 cm of the stone placed before, so turning there scrapes it
            cmd, done = self.goto(ctx, self.rot_goal, self.carry)
            if done:
                self.substep = 2
                self.ctrl.goal = None
            return cmd
        if self.substep == 1:
            self.buffer.extend(o for o in ctx.stone_observations if o.time_s >= self.window_start)
            if ctx.t - self.window_start < 0.4:
                return None
            est = self._relative_stone(ctx)
            before = self.target.get("level", 0)
            after = est["level"] if est else None
            confirmed = after is not None and after < before
            self.log("grasp_visual_check", t=ctx.t, level_before=before, level_after=after, confirmed=confirmed)
            self.result["grasp_visual_confirmed"] = confirmed
            if not confirmed:
                self.fail(ctx.t, "grasp", "stack top unchanged after lift (vision)")
                return None
            self.substep = 4
            self.ctrl.goal = None
            pp = ctx.estimate.pose
            self.rot_goal = Pose2D(pp.x, pp.y, self.job.drop_pose.yaw)
            return None
        cmd, done = self.goto(ctx, self.job.drop_pose, self.carry)
        if done:
            self.transition("RELEASE", ctx.t, f"at drop pose for {self.job.zone} level {self.job.drop_level}")
        return cmd

    def state_release(self, ctx):
        job = self.job
        if self.substep == 0:
            ctx.gripper.issue(f"level{job.drop_level}", ctx.t, timeout_s=4.0)
            self.substep = 1
            return None
        if self.substep in (1, 2):
            a = ctx.gripper.poll(ctx.t)
            if a is not None and not a.done:
                return None
            if self.substep == 1:
                if a is not None and not a.success:
                    self.log("release_warning", t=ctx.t, detail=a.detail)
                ctx.gripper.issue("open", ctx.t)
                self.open_t = ctx.t
                self.substep = 2
                return None
            if ctx.t - self.open_t < 1.3:   # the jaws must be fully apart before any motion, or they drag the stone
                return None
            p = ctx.estimate.pose
            sx, sy = p.compose(GRIPPER_REACH_M, 0.0)
            from .field import stone_footprint
            zone = _zone(job.zone)
            fp = stone_footprint(sx, sy, p.yaw + math.pi / 2)
            placed = {"job": self.job_i, "level": job.drop_level, "x": sx, "y": sy, "zone": job.zone,
                      "in_zone": zone.overlaps(fp), "fully_in_zone": zone.contains(fp), "placed_at": ctx.t}
            self.result["placements"].append(placed)
            self.result["stones_placed"] += 1
            self.result["release_done"] = True
            self.log("release", t=ctx.t, **placed)
            if job.drop_level == 1:
                self.built.append((zone.center[0], zone.center[1], zone_axis_yaw(zone)))
            b = self.plan.release_backoff_m
            self.backoff_goal = Pose2D(p.x - math.cos(p.yaw) * b, p.y - math.sin(p.yaw) * b, p.yaw)
            self.substep = 3
            self.ctrl.goal = None
            return None
        if self.substep == 3 and job.drop_level < 3 and self.job_i + 1 < len(self.jobs):
            # The drop pose is only ~0.2 m from the quarry stack, so reversing out would shove the stack with the
            # chassis.  Raise the open jaws above the stones just placed instead, then drive off in any direction.
            ctx.gripper.issue("lift", ctx.t, timeout_s=4.0)
            self.substep = 4
            return None
        if self.substep == 4:
            a = ctx.gripper.poll(ctx.t)
            if a is not None and not a.done:
                return None
            self._next_job(ctx)
            return None
        # last stone of a cycle: reverse straight out so the jaws slide off the stone ends (the quarry is empty)
        cmd, done = self.goto(ctx, self.backoff_goal, replace(self.precise, pos_tolerance=0.02, settle_s=0.0))
        if done:
            self._next_job(ctx)
        return cmd

    def _next_job(self, ctx):
        prev = self.job
        prev_target = dict(self.target or {})
        prev_level = prev_target.get("level")
        self.job_i += 1
        if self.job_i >= len(self.jobs):
            self.job = None
            self.transition("RETURN", ctx.t, "plan complete")
            return
        nxt = self.jobs[self.job_i]
        if not self._can_start(ctx, nxt):
            self.job = None
            self.transition("RETURN", ctx.t, "no time for another stone")
            return
        self._start_job()
        if self.plan.fast_followup and nxt.quarry == prev.quarry and prev_level and prev_level > 1:
            self._followup_target(ctx, prev_level - 1, prev_target)
            return
        self.transition("TARGET_SELECTION", ctx.t, f"next stone: {nxt.quarry} -> {nxt.zone} level {nxt.drop_level}")

    def _followup_target(self, ctx, level, prev):
        """Next stone of the stack just worked on: it sits where the previous one was (measured with the side
        tag), one level lower."""
        q = quarry(self.job.quarry)
        yaw = self._approach_yaw(q)
        n = prev.get("normal") or (-math.cos(yaw), -math.sin(yaw))
        cx, cy = (prev["center"][0], prev["center"][1]) if prev.get("center") else q.center
        self.target = {"quarry": q.name, "center": [cx, cy, STONE_LEVEL_CENTER_Z[level - 1]], "level": level,
                       "long_axis_yaw": q.long_axis_yaw, "normal": list(n), "observations": 0, "prior": True}
        self.log("target", t=ctx.t, **self.target)
        self.transition("APPROACH", ctx.t, f"follow-up stone, level {level}, from the map")

    def state_return(self, ctx):
        if self.substep == 0:
            ctx.gripper.issue("open", ctx.t)       # free the jaws (no-op if already open)
            self.substep = 1
        elif ctx.gripper.action is not None and not ctx.gripper.action.done:
            ctx.gripper.poll(ctx.t)
        goal = Pose2D(*self.cfg.arrival_pose)
        if self.substep == 1:
            # The jaws are still at the height of the last stone on the wall: leaving with them pointing at the wall
            # would catch it.  Once its quarry is empty, turn the jaws away from the wall (towards the table edge) first.
            self.substep = 2
            pl = self.result["placements"]
            if pl:
                q = self.jobs[pl[-1]["job"]].quarry
                if self.taken.get(q, 0) >= 3:
                    self.ret_turn = Pose2D(ctx.estimate.pose.x, ctx.estimate.pose.y,
                                           math.pi if quarry(q).center[0] > 0 else 0.0)
                    self.substep = 3
                    self.ctrl.goal = None
        if self.substep == 3:
            cmd, done = self.goto(ctx, self.ret_turn, self.normal)
            if done:
                self.substep = 2
                self.ctrl.goal = None
            return cmd
        cmd, done = self.goto(ctx, goal, self.normal)
        if done:
            inside = YELLOW_THRONE_ROOM.contains(robot_footprint(ctx.estimate.pose))
            self.result["returned"] = True
            self.result["arrival_estimate"] = {"inside": inside, "pose": ctx.estimate.pose.as_list()}
            self.transition("SAFE_STOP", ctx.t, f"arrived (estimated fully inside: {inside})")
        return cmd


def _seg_dist(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))
