"""Coordinated match strategies: the existing cycle executors plus a director, a time budget and PAMI corridors.

``CoordinationMixin`` is added in front of ``StackMatchStrategy`` (whole-stack cycles) or ``FullMatchStrategy``
(stone-by-stone cycles).  It changes *what is decided and when*, never how a cycle is executed (routing, alignment,
grasp, release stay the reference code).  Three independent features, each switchable in the run configuration
(``coordination`` section) so that their contributions can be measured one by one:

``time_management``
    Durations come from matches (``durations``) and are corrected online; the old fixed per-stone budget is gone.
    The return deadline follows the robot's actual distance to the throne room; a cycle that can no longer finish
    before its deadline is abandoned as soon as that is known (``abort``), not after the state's timeout.
``pami_coordination``
    The PAMI corridors (``corridors``) become deadlines: no objective that touches one is started unless the
    robot can be out of it before the station's last decision (85 s minus a margin), and the same check is repeated
    while it works.  The robot publishes compact intent messages to the team station (``intent``).
``dynamic_objectives``
    The next cycle is chosen by the ``director`` at each decision point (start, after a release, after a failure)
    from time left, expected points, failures so far and the opponents seen by the LiDAR and the beacons.

Nothing here reads the simulator beyond what the reference program already uses: the estimate, the LiDAR tracks, the
beacon-fused opponent positions, the actuator feedback and the match clock.  Everything is in the team frame, so both
colours run the same code.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from ..field import YELLOW_THRONE_ROOM, quarry, robot_footprint
from ..full_match import FullMatchStrategy, Job, _zone
from ..geometry import Pose2D
from ..stack_match import StackMatchStrategy
from .corridors import CorridorConfig, PamiCorridors
from .director import Director, DirectorConfig, Objective
from .durations import DurationConfig, DurationModel
from .intent import Intent, IntentSender

WORK_STATES = ("TARGET_SELECTION", "APPROACH", "ALIGNMENT", "GRASP", "LIFT")
COMMITTED_STATES = ("TRANSPORT", "RELEASE")
# Least time still needed from each state to finish the cycle (s, nominal, before the online correction).
REMAINING_FLOOR_S = {"TARGET_SELECTION": 9.0, "APPROACH": 7.0, "ALIGNMENT": 6.0, "GRASP": 4.5, "LIFT": 4.0,
                     "TRANSPORT": 5.0, "RELEASE": 1.5}


@dataclass
class CoordinationConfig:
    time_management: bool = True
    pami_coordination: bool = True
    pami_team: bool | None = None       # does this team really field PAMIs?  None: ask the supervisor (MATRIX_PAMI_TEAM)
    dynamic_objectives: bool = True
    durations: dict = field(default_factory=dict)
    director: dict = field(default_factory=dict)
    corridors: dict = field(default_factory=dict)
    abort_slack_s: float = 1.0          # lateness tolerated before a cycle is abandoned
    cycle_budget_factor: float = 1.5     # abandon a cycle still before its lift after this x the nominal cycle time (0: off)
    return_margin_s: float = 2.0        # safety between the projected arrival and the end of the match
    intent_period_s: float = 0.5
    intent_link: dict = field(default_factory=dict)        # scenario: emulated robot -> station link
    replan_on_opponent: bool = True
    unstick: bool = True                # back away when commanded motion produces none
    stuck_s: float = 2.5
    stuck_move_m: float = 0.02
    stuck_turn_rad: float = 0.05
    stuck_max: int = 2
    unstick_s: float = 1.0
    unstick_speed_m_s: float = 0.25
    verify_arrival: bool = True         # after reaching the arrival pose, let the estimate settle and re-approach if it is not inside
    verify_settle_s: float = 1.2
    verify_tolerance_m: float = 0.03
    verify_max: int = 3
    slip_recovery: bool = True          # breakaway boost on stalled low-speed motion, accept a stalled near-goal (control.MotionLimits)
    boost_max: float = 4.0
    relax_after_s: float = 2.0
    stuck_report_s: float = 8.0         # a robot that was stuck this recently does not promise a clear time


def resolve_pami_team(configured):
    """Explicit configuration wins; otherwise the supervisor says (``MATRIX_PAMI_TEAM`` = 1 for the team that fields PAMIs,
    0 for the other); with no information at all no PAMI is assumed (no phantom points)."""
    if configured is not None:
        return bool(configured)
    import os
    return os.environ.get("MATRIX_PAMI_TEAM") == "1"


def coordination_from(run_cfg):
    raw = dict(run_cfg.get("coordination") or {})
    known = set(CoordinationConfig.__dataclass_fields__)
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f"unknown coordination keys: {sorted(unknown)}")
    return CoordinationConfig(**raw)


class CoordinationMixin:
    """Mixed in front of a FullMatchStrategy subclass; call ``_coord_setup`` at the end of ``__init__``."""

    def _coord_setup(self, coord: CoordinationConfig, sender: IntentSender | None):
        self.coord = coord
        self.durations = DurationModel(DurationConfig(**coord.durations))
        self.corridors = PamiCorridors(CorridorConfig(**coord.corridors))
        self.sender = sender
        if coord.slip_recovery:
            for lim in (self.slow, self.precise, self.carry, self.normal):
                lim.breakaway_boost_max = coord.boost_max
            for lim in (self.slow, self.precise):
                lim.relax_after_s = coord.relax_after_s
        # PAMI points exist only for a team that actually fields PAMIs: otherwise no corridor is worth anything, nothing
        # is published and no objective is judged by the corridors (the director's ``pami_points`` is 0).
        self.pami_team = resolve_pami_team(coord.pami_team)
        self.pami_on = bool(coord.pami_coordination and self.pami_team)
        self.objectives = self._build_objectives()
        director_cfg = {**coord.director, **({} if self.pami_team else {"pami_points": 0.0})}
        self.director = Director(self.objectives, self.durations, self.corridors, DirectorConfig(**director_cfg))
        self._by_cycle = {o.cycle: o for o in self.objectives}
        self._planned = False
        self._job_t0 = 0.0
        self._cycle_t0 = 0.0
        self._cycle_pos = None
        self._cycle_dist = 0.0
        self._release_t = 0.0
        self._last = None
        self._last_intent_t = -1e9
        self._stuck_ref = None
        self._stuck_count = 0
        self._last_stuck_t = -1e9
        self._verify = None
        self._verify_done = False
        self._unstick_until = None
        self._unstick_cmd = None
        self._decision_cache = None
        self._aborted = set()
        self._stats = {"decisions": [], "aborts": [], "learning": [], "replans": 0, "intents_sent": 0,
                       "corridor_exit_t": None, "arrival_checks": 0, "deadline_clear_by_s": self.corridors.clear_by_s, "stuck": []}
        self.result["coordination"] = self._stats
        self.log("coordination", features={"time_management": coord.time_management, "pami_coordination": coord.pami_coordination,
                                           "pami_team": self.pami_team, "slip_recovery": coord.slip_recovery,
                                           "dynamic_objectives": coord.dynamic_objectives},
                 intent_link=sender is not None, objectives=[o.oid for o in self.objectives],
                 durations=self.durations.table.source, clear_by_s=self.corridors.clear_by_s)

    # -- objectives ------------------------------------------------------------------------------------------------
    def _legs(self):
        return ("stack",)

    def _stones_per_cycle(self, cycle):
        return 3

    def _build_objectives(self):
        out = []
        cfg = self.cfg
        ids = [f"{c['quarry']}>{c['zone']}" for c in self.plan.cycles]
        points = {}
        for ci, c in enumerate(self.plan.cycles):
            q = quarry(c["quarry"])
            yaw = self._approach_yaw(q)
            n = (-math.cos(yaw), -math.sin(yaw))
            obs = (q.center[0] + n[0] * cfg.observe_distance_m, q.center[1] + n[1] * cfg.observe_distance_m)
            pick = self.pick_pose(c["quarry"])
            drop = self.drop_pose(c["quarry"], c["zone"])
            b = self.plan.release_backoff_m
            exit_xy = (drop.x - math.cos(drop.yaw) * b, drop.y - math.sin(drop.yaw) * b)
            poses = [obs, (pick.x, pick.y), (drop.x, drop.y), exit_xy]
            exposure = frozenset()
            if self.pami_on:
                exposure = frozenset(self.corridors.exposure(poses) | self.corridors.exposure_along((pick.x, pick.y),
                                                                                                   (drop.x, drop.y)))
            points[ci] = (obs, (drop.x, drop.y), exit_xy, exposure, c)
        # a built wall makes a quarry next to it unworkable (jaws and chassis touch it): derive, do not list
        blocks = {i: set() for i in range(len(self.plan.cycles))}
        for a, ca in enumerate(self.plan.cycles):
            zone = _zone(ca["zone"])
            for b_, cb in enumerate(self.plan.cycles):
                if a == b_:
                    continue
                obs_b, _, _, _, _ = points[b_]
                pick_b = self.pick_pose(cb["quarry"])
                near = min(_point_polygon_distance(obs_b, zone.polygon), _point_polygon_distance((pick_b.x, pick_b.y), zone.polygon))
                if near < 0.30:
                    blocks[a].add(ids[b_])
        for ci, c in enumerate(self.plan.cycles):
            obs, drop_xy, exit_xy, exposure, _ = points[ci]
            stones = self._stones_per_cycle(c)
            out.append(Objective(ids[ci], ci, self._legs_for(c), stones, obs, drop_xy, exit_xy, exposure, frozenset(blocks[ci])))
        return out

    def _legs_for(self, cycle):
        return self._legs()

    def objective_of_job(self, job):
        return self._by_cycle[job.cycle]

    def _first_job_index(self, cycle):
        return next(i for i, j in enumerate(self.jobs) if j.cycle == cycle)

    # -- context -----------------------------------------------------------------------------------------------------
    def _opponents(self, ctx):
        out = [(o[0], o[1]) for o in (getattr(ctx, "opponents", None) or [])]
        try:
            out += [(t.x, t.y) for t in ctx.lidar.confirmed()]
        except AttributeError:
            pass
        return out

    def step(self, ctx):
        self._last = ctx
        if not self._planned and self.state not in ("INIT",):
            self._planned = True
            self._initial_plan(ctx)
        return super().step(ctx)

    # -- feasibility (time management) --------------------------------------------------------------------------------
    def _return_end(self, t, xy):
        return t + self.durations.return_s(math.dist(xy, self.director.cfg.throne_xy))

    def _arrive_by(self):
        return self.director.cfg.arrive_by_s

    def _job_deadline(self, obj):
        """Latest time the objective may end and still leave the robot time to be home (the PAMI corridors are a value
        in the director's comparison, not a deadline here)."""
        return self._arrive_by() - self.durations.return_s(math.dist(obj.exit_xy, self.director.cfg.throne_xy))

    def _can_start(self, ctx, job):
        """Can this job (the next one of the plan) still be finished, the robot clear and home in time?"""
        if not self.coord.time_management:
            return super()._can_start(ctx, job)
        obj = self.objective_of_job(job)
        pos = (ctx.estimate.pose.x, ctx.estimate.pose.y)
        kind = obj.legs[min(job.drop_level - 1, len(obj.legs) - 1)] if len(obj.legs) > 1 else obj.legs[0]
        dist = math.dist(pos, obj.work_xy) * 1.3 if (job.first_of_cycle or len(obj.legs) == 1) else 0.0
        t_end = ctx.t + self.durations.cycle_s(kind, dist)
        t_exit = t_end + self.durations.exit_s(kind)
        ok = self._return_end(t_exit, obj.exit_xy) <= self._arrive_by() and \
            self.director.net_value(obj, t_exit, self._opponents(ctx) if self.coord.dynamic_objectives else ()) > 0.0
        self.log("time_guard", t=ctx.t, job=self.job_i, projected_drop=t_end, projected_exit=t_exit,
                 deadline=self._job_deadline(obj), ok=ok, model_scale=round(self.durations.scale, 3))
        return ok

    def _job_estimate(self, job):
        if not self.coord.time_management:
            return super()._job_estimate(job)
        obj = self.objective_of_job(job)
        return self.durations.cycle_s(obj.legs[0], 0.0)

    def _return_estimate(self, pose):
        if not self.coord.time_management:
            return super()._return_estimate(pose)
        return self.durations.return_s(math.hypot(self.cfg.arrival_pose[0] - pose.x, self.cfg.arrival_pose[1] - pose.y))

    # -- decisions -------------------------------------------------------------------------------------------------
    def _plan(self, ctx, exclude=()):
        pos = (ctx.estimate.pose.x, ctx.estimate.pose.y)
        opp = self._opponents(ctx) if self.coord.dynamic_objectives else ()
        plan = self.director.plan(ctx.t, pos, opp, exclude)
        entry = {"t": round(ctx.t, 2), "from": [round(pos[0], 2), round(pos[1], 2)], "choice": plan.sequence[:1],
                 "sequence": plan.sequence, "expected_points": round(plan.expected_points, 2), "home_s": round(plan.end_s, 1),
                 "candidates": plan.candidates, "reason": plan.reason, "opponents": [[round(a, 2), round(b, 2)] for a, b in opp],
                 "model_scale": round(self.durations.scale, 3)}
        self._stats["decisions"].append(entry)
        self.log("director", **entry)
        return plan

    def _initial_plan(self, ctx):
        if not self.coord.dynamic_objectives:
            return
        plan = self._plan(ctx)
        if plan.sequence:
            idx = self._first_job_index(self._oid_cycle(plan.sequence[0]))
            if idx != self.job_i:
                self.job_i = idx
                self._start_job()

    def _oid_cycle(self, oid):
        return next(o.cycle for o in self.objectives if o.oid == oid)

    def _cycle_complete(self, job):
        return job is None or not any(j.cycle == job.cycle and j.drop_level > job.drop_level for j in self.jobs)

    def _choose_next_index(self, ctx, prev, exclude=()):
        """Index of the next job, or None when the robot should go home."""
        if prev is not None and not self._cycle_complete(prev) and prev.cycle not in self._aborted:
            nxt = self.job_i + 1
            return nxt if nxt < len(self.jobs) and self._can_start(ctx, self.jobs[nxt]) else None
        if prev is not None and prev.cycle not in self._aborted and self._cycle_complete(prev):
            self.director.mark_done(self.objective_of_job(prev).oid)
        if self.coord.dynamic_objectives:
            key = (self.job_i, round(ctx.t, 1))
            if self._decision_cache and self._decision_cache[0] == self.job_i and ctx.t - self._decision_cache[1] < 4.0:
                plan_seq = self._decision_cache[2]
            else:
                plan_seq = self._plan(ctx, exclude).sequence
                self._decision_cache = (self.job_i, ctx.t, plan_seq)
            if not plan_seq:
                return None
            idx = self._first_job_index(self._oid_cycle(plan_seq[0]))
            return idx if self._can_start(ctx, self.jobs[idx]) else None
        # static order, as the reference, but with the real time budget
        done_cycle = prev.cycle if prev is not None else -1
        nxt = next((i for i, j in enumerate(self.jobs) if j.cycle > done_cycle and j.cycle not in self._aborted), None)
        return nxt if nxt is not None and self._can_start(ctx, self.jobs[nxt]) else None

    def _next_heading(self, ctx):
        prev = self.job
        if prev is not None and self.coord.dynamic_objectives and self._cycle_complete(prev):
            self.director.mark_done(self.objective_of_job(prev).oid) if prev.cycle not in self._aborted else None
            plan = self._plan(ctx)
            self._decision_cache = (self.job_i, ctx.t, plan.sequence)
            if plan.sequence:
                from ..field import quarry as _q
                obj = next(o for o in self.objectives if o.oid == plan.sequence[0])
                return self._approach_yaw(_q(self.plan.cycles[obj.cycle]["quarry"]))
            return self.cfg.arrival_pose[2]
        return super()._next_heading(ctx)

    def _record_cycle(self, ctx, prev):
        """Learn from the finished cycle: predicted (table) vs measured previous-release -> release."""
        if prev is None or self._cycle_pos is None:
            return
        obj = self.objective_of_job(prev)
        kind = obj.legs[min(prev.drop_level - 1, len(obj.legs) - 1)] if len(obj.legs) > 1 else obj.legs[0]
        dist = self._cycle_dist
        predicted = self.durations.unscaled_cycle_s(kind, dist)
        measured = self._release_t - self._cycle_t0
        scale = self.durations.observe(predicted, measured)
        self._stats["learning"].append({"job": self.job_i, "kind": kind, "dist": round(dist, 2),
                                        "predicted": round(predicted, 1), "measured": round(measured, 1),
                                        "scale": round(scale, 3)})

    def _learn_from_partial(self, t):
        """A cycle that failed after ``elapsed`` seconds would have taken at least that long: if it already exceeds
        the table's estimate, the robot is slower than the table says (slip, crowd) and the model must know."""
        if self.job is None:
            return
        obj = self.objective_of_job(self.job)
        kind = obj.legs[min(self.job.drop_level - 1, len(obj.legs) - 1)] if len(obj.legs) > 1 else obj.legs[0]
        predicted = self.durations.unscaled_cycle_s(kind, self._cycle_dist)
        elapsed = t - self._cycle_t0
        if elapsed > predicted:
            scale = self.durations.observe(predicted, elapsed)
            self._stats["learning"].append({"job": self.job_i, "kind": kind, "partial": True, "predicted": round(predicted, 1),
                                            "measured": round(elapsed, 1), "scale": round(scale, 3)})

    def _next_job(self, ctx):
        prev = self.job
        prev_target = dict(self.target or {})
        prev_level = prev_target.get("level")
        self._release_t = ctx.t
        self._record_cycle(ctx, prev)
        idx = self._choose_next_index(ctx, prev)
        if idx is None:
            self.job_i = len(self.jobs)
            self.job = None
            self.transition("RETURN", ctx.t, "no objective can be finished in time" if self._planned else "plan complete")
            return
        self.job_i = idx
        nxt = self.jobs[idx]
        self._start_job()
        self._mark_job_start(ctx)
        if self.plan.fast_followup and nxt.quarry == prev.quarry and prev_level and prev_level > 1 and nxt.cycle == prev.cycle:
            self._followup_target(ctx, prev_level - 1, prev_target)
            return
        self.transition("TARGET_SELECTION", ctx.t, f"next: {nxt.quarry} -> {nxt.zone} level {nxt.drop_level}")

    def _mark_job_start(self, ctx):
        self._job_t0 = ctx.t
        self._cycle_t0 = ctx.t
        p = ctx.estimate.pose
        obj = self.objective_of_job(self.jobs[self.job_i])
        self._cycle_pos = (p.x, p.y)
        self._cycle_dist = math.dist((p.x, p.y), obj.work_xy) * 1.3 if self.jobs[self.job_i].first_of_cycle or len(obj.legs) == 1 else 0.0

    def state_departure(self, ctx):
        if self._cycle_pos is None:
            self._mark_job_start(ctx)
            self._cycle_t0 = 0.0
        return super().state_departure(ctx)

    # -- failure and abandonment -----------------------------------------------------------------------------------
    FAIL_KINDS = ("perception", "alignment", "grasp", "timeout", "lift", "deadline", "obstacle")

    def fail(self, t, kind, detail, next_state="RETURN"):
        """A failed cycle is recorded for the director, which then picks the best remaining objective (or home)."""
        in_cycle = self.job is not None and self.state in WORK_STATES + COMMITTED_STATES and kind in self.FAIL_KINDS
        if in_cycle:
            self.director.mark_failed(self.objective_of_job(self.job).oid, unavailable=(kind == "perception"))
            self._pending_open = True      # free the jaws whatever comes next (no-op when open)
            self._learn_from_partial(t)
        if in_cycle and self.coord.dynamic_objectives and next_state in ("RETURN", "SAFE_STOP") and self._last is not None \
                and self.skips < self.plan.max_job_skips and self.state in WORK_STATES:
            ctx, failed = self._last, self.job
            self._aborted.add(failed.cycle)
            self._decision_cache = None
            idx = self._choose_next_index(ctx, failed, exclude=(self.objective_of_job(failed).oid,))
            if idx is not None:
                failure = {"t": t, "state": self.state, "kind": kind, "detail": detail}
                self.log("failure", **failure)
                if self.result["first_failure"] is None:
                    self.result["first_failure"] = failure
                self.skips += 1
                self.result["skipped_cycles"] += 1
                self.log("cycle_skipped", t=t, cycle=failed.cycle, next_job=idx, reason=f"{kind}: {detail}")
                self.job_i = idx
                self._start_job()
                self._mark_job_start(ctx)
                self._pending_open = True
                self.transition("TARGET_SELECTION", t, f"cycle skipped ({kind})")
                return
            # nothing else can be finished: go home (no static-order skipping behind the director's back)
            return super(FullMatchStrategy, self).fail(t, kind, detail, next_state)
        return super().fail(t, kind, detail, next_state)

    # -- supervision each tick -----------------------------------------------------------------------------------------
    def supervise(self, ctx, proposed):
        unstick = self._stuck_guard(ctx, proposed)
        if unstick is not None:
            return super().supervise(ctx, unstick)
        if self.coord.time_management and self.state not in ("INIT", "SAFE_STOP"):
            self._update_return_deadline(ctx)
            if self._watchdog(ctx):
                return proposed.__class__()
        out = super().supervise(ctx, proposed)
        self._maybe_publish(ctx)
        return out

    # -- arrival check -----------------------------------------------------------------------------------------------
    def transition(self, new, t, reason=""):
        """Reaching the arrival pose is not the end while the estimate may still move: on slippery ground the wheels
        over-measure the last metres (measured: estimate 1.36 m, truth 1.17 m, then a LiDAR landmark fix pulls the estimate
        back to the truth a second later, after the robot had already stopped 16 cm short of the throne room)."""
        if (new == "SAFE_STOP" and self.state == "RETURN" and reason.startswith("arrived") and self.coord.verify_arrival
                and not self._verify_done):
            n = 0 if self._verify is None else self._verify["n"]
            self._verify = {"t0": t, "n": n}
            self.log("arrival_check", t=t, attempt=n, phase="settling")
            return
        super().transition(new, t, reason)

    def state_return(self, ctx):
        v = self._verify
        if v is None:
            return super().state_return(ctx)
        from ..control import BodyCommand
        if v["t0"] is None:
            return super().state_return(ctx)               # approaching again: the base return drives to the arrival pose
        if ctx.t - v["t0"] < self.coord.verify_settle_s:
            return BodyCommand()
        p, g = ctx.estimate.pose, Pose2D(*self.cfg.arrival_pose)
        off = math.hypot(p.x - g.x, p.y - g.y)
        inside = YELLOW_THRONE_ROOM.contains(robot_footprint(p))
        time_left = self.cfg.final_stop_time_s - ctx.t
        good = inside and off <= self.coord.verify_tolerance_m
        self.log("arrival_check", t=ctx.t, attempt=v["n"], inside=inside, offset_m=round(off, 3), good=good,
                 sigma_xy=ctx.estimate.sigma_xy)
        if good or v["n"] >= self.coord.verify_max or time_left < 4.0:
            self._verify_done = True
            self._stats["arrival_checks"] = v["n"] + 1
            self.result["arrival_estimate"] = {"inside": inside, "pose": p.as_list()}
            super().transition("SAFE_STOP", ctx.t, f"arrived (estimated fully inside: {inside}, checked {v['n'] + 1}x)")
            return BodyCommand()
        self._verify = {"t0": None, "n": v["n"] + 1}        # not there: approach again, check again when done
        self.ctrl.reset()
        self.ctrl.goal = None
        return BodyCommand()

    # -- stuck detection ---------------------------------------------------------------------------------------------
    def _stuck_guard(self, ctx, proposed):
        """A robot that is commanded to move but does not (jaws caught on a stone, wall or robot) is backed away from
        the contact, then tries again; the cycle is reported as failed after ``stuck_max`` attempts."""
        c = self.coord
        if not c.unstick or self.state in ("INIT", "SAFE_STOP") or self.hold_reason is not None:
            self._stuck_ref = None
            return None
        p = ctx.estimate.pose
        if self._unstick_until is not None:
            if ctx.t < self._unstick_until:
                return self._unstick_cmd
            self._unstick_until = None
            self.ctrl.reset()
            self._stuck_ref = None
        if proposed is None or proposed.is_zero:
            self._stuck_ref = None
            return None
        moved = self._stuck_ref is not None and (math.hypot(p.x - self._stuck_ref[1], p.y - self._stuck_ref[2]) > c.stuck_move_m
                                                  or abs(math.remainder(p.yaw - self._stuck_ref[3], 2 * math.pi)) > c.stuck_turn_rad)
        if self._stuck_ref is None or moved:
            self._stuck_ref = (ctx.t, p.x, p.y, p.yaw)
            return None
        if ctx.t - self._stuck_ref[0] < c.stuck_s:
            return None
        self._stuck_count += 1
        self._last_stuck_t = ctx.t
        self._stats["stuck"].append({"t": round(ctx.t, 2), "state": self.state, "pose": [round(p.x, 2), round(p.y, 2)]})
        self.log("stuck", t=ctx.t, state=self.state, pose=p.as_list(), attempt=self._stuck_count)
        self._stuck_ref = None
        from ..control import BodyCommand
        if self._stuck_count > c.stuck_max and self.job is not None and self.state in WORK_STATES:
            self._stuck_count = 0
            self.fail(ctx.t, "obstacle", "stuck: commanded motion produces none")
            return BodyCommand()
        self._unstick_until = ctx.t + c.unstick_s
        self._unstick_cmd = BodyCommand(-c.unstick_speed_m_s, 0.0, 0.0)      # away from the jaws
        return self._unstick_cmd

    def _update_return_deadline(self, ctx):
        p = ctx.estimate.pose
        latest = self.director.cfg.arrive_by_s - self.durations.return_s(
            math.hypot(self.cfg.arrival_pose[0] - p.x, self.cfg.arrival_pose[1] - p.y)) - self.coord.return_margin_s
        self.cfg.return_time_s = min(self._configured_return_time, latest)

    @property
    def _configured_return_time(self):
        if not hasattr(self, "_cfg_return_time"):
            self._cfg_return_time = self.cfg.return_time_s
        return self._cfg_return_time

    def _watchdog(self, ctx):
        """Abandon a cycle that cannot finish by its deadline, before the state's own timeout would."""
        if self.job is None or self.state not in WORK_STATES:
            return False
        obj = self.objective_of_job(self.job)
        deadline = self._job_deadline(obj)
        kind = obj.legs[min(self.job.drop_level - 1, len(obj.legs) - 1)] if len(obj.legs) > 1 else obj.legs[0]
        elapsed = ctx.t - self._job_t0
        nominal = self.durations.table.cycle[kind].fixed_s
        budget = self.coord.cycle_budget_factor * nominal * self.durations.scale
        if self.grasp_attempts < 1:
            budget *= 1.6          # a slow but progressing alignment is left alone longer than a retrying grasp
        if budget > 0 and elapsed > budget and self.skips < self.plan.max_job_skips:
            # still before the lift: a cycle that has already taken this long (retries, slow alignment) is not going
            # to pay back; give the time to another objective instead of waiting for the state's own timeout
            self._stats["aborts"].append({"t": round(ctx.t, 2), "state": self.state, "job": self.job_i, "budget": round(budget, 1)})
            self.log("abort", t=ctx.t, state=self.state, job=self.job_i, elapsed=elapsed, budget=budget,
                     reason="cycle budget exceeded")
            self.fail(ctx.t, "timeout", f"cycle budget {budget:.0f}s exceeded in {self.state}")
            return True
        remaining = max(REMAINING_FLOOR_S.get(self.state, 4.0), nominal - elapsed) * self.durations.scale * self.durations.cfg.safety
        eta = ctx.t + remaining + self.durations.exit_s(kind)
        if eta <= deadline + self.coord.abort_slack_s:
            return False
        self._stats["aborts"].append({"t": round(ctx.t, 2), "state": self.state, "job": self.job_i, "eta": round(eta, 1),
                                      "deadline": round(deadline, 1)})
        self.log("abort", t=ctx.t, state=self.state, job=self.job_i, eta=eta, deadline=deadline,
                 reason="cannot finish before the deadline")
        self._learn_from_partial(ctx.t)
        self._aborted.add(self.job.cycle)
        self.job = None
        self._pending_open = True
        self.transition("RETURN", ctx.t, "abort: objective cannot be finished in time")
        return True

    # -- intent -----------------------------------------------------------------------------------------------------------
    def _maybe_publish(self, ctx):
        if self.sender is None or not self.pami_on or ctx.t - self._last_intent_t < self.coord.intent_period_s:
            return
        self._last_intent_t = ctx.t
        p = ctx.estimate.pose
        here = self.corridors.blocked_by(p.x, p.y)
        working = self.job is not None and self.state in WORK_STATES + COMMITTED_STATES
        obj = self.objective_of_job(self.job) if self.job is not None else None
        corridors = set(here) | (set(obj.exposure) if working and obj else set())
        final = self.state in ("RETURN", "SAFE_STOP") or self.job is None
        if not corridors:
            clear_by = ctx.t
        elif working and obj is not None:
            kind = obj.legs[min(self.job.drop_level - 1, len(obj.legs) - 1)] if len(obj.legs) > 1 else obj.legs[0]
            nominal = self.durations.table.cycle[kind].fixed_s
            remaining = max(REMAINING_FLOOR_S.get(self.state, 4.0), nominal - (ctx.t - self._job_t0)) * self.durations.scale
            clear_by = ctx.t + remaining + self.durations.exit_s(kind)
        else:
            clear_by = ctx.t + self.corridors.clear_radius_m / 0.4 + 2.0
        intent = Intent(ctx.t, self.sender.next_seq(), self.state, p.x, p.y, p.yaw, ctx.estimate.sigma_xy,
                        frozenset(corridors), clear_by, self.job.cycle if self.job is not None else 255,
                        self.state in COMMITTED_STATES,
                        self.hold_reason is not None, final,
                        stuck=self._unstick_until is not None or ctx.t - self._last_stuck_t < self.coord.stuck_report_s)
        if self.sender.send(intent):
            self._stats["intents_sent"] += 1
        if not here and self._stats["corridor_exit_t"] is None and ctx.t > 60.0:
            self._stats["corridor_exit_t"] = round(ctx.t, 1)


def _point_polygon_distance(p, polygon):
    best = math.inf
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
        best = min(best, math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy)))
    return best


class CoordinatedStackStrategy(CoordinationMixin, StackMatchStrategy):
    def __init__(self, config, log, plan=None, coord: CoordinationConfig | None = None, sender=None):
        StackMatchStrategy.__init__(self, config, log, plan)
        self._coord_setup(coord or CoordinationConfig(), sender)


class CoordinatedFullStrategy(CoordinationMixin, FullMatchStrategy):
    def __init__(self, config, log, plan=None, coord: CoordinationConfig | None = None, sender=None):
        FullMatchStrategy.__init__(self, config, log, plan)
        self._coord_setup(coord or CoordinationConfig(), sender)

    def _legs_for(self, cycle):
        return ("stone_first",) + ("stone_follow",) * (int(cycle.get("stones", 3)) - 1)

    def _stones_per_cycle(self, cycle):
        return int(cycle.get("stones", 3))
