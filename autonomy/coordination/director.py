"""Receding-horizon choice of the next objective.

Why a director on top of the match state machine: the state machine (``strategy``/``full_match``/``stack_match``) is
good at *executing* one cycle (observe, align, grasp, transport, release); it executes whatever its static plan lists
next.  The director decides *which* cycle comes next, from the time left, the durations measured on matches, the
PAMI corridors, the opponent and what already failed.  It is a table, not a learner: every decision lists the
sequences it compared, with their expected points, so the team can read why a cycle was chosen and edit the rules.

Expected points of a sequence = sum over its objectives of ``p_success * points`` (1 point per stone, 5 more for a
complete wall) + the arrival bonus when the robot can still be home on time.  A sequence is feasible when, after
each objective:

* it can still drive home and stop inside the throne room before ``arrive_by_s``.

The PAMI corridors are a **value**, not a veto: each corridor is worth ``pami_points`` (one PAMI, one douve) provided the
robot has left it by the corridor's clear time (``corridors.clear_by_s``, a margin before the station's last
decision), and ``late_factor`` of it when it leaves later but still in time for a waiting PAMI to reach its douve
(``corridors.latest_clear_s``: the PAMI stops 0.40 m before an obstacle and resumes when it goes away).  So a cycle that
blocks a corridor is still taken when its points outweigh the PAMI points it costs.

Deterministic: ties are broken by the earlier end time, then by the plan order.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .corridors import PamiCorridors
from .durations import DurationModel


def objective_points(stones: int) -> int:
    return stones + (5 if stones >= 3 else 0)


@dataclass(frozen=True)
class Objective:
    oid: str                       # "<quarry>><zone>"
    cycle: int                     # index in the strategy's cycle list
    legs: tuple                    # duration kinds in order, e.g. ("stack",) or ("stone_first", "stone_follow", "stone_follow")
    stones: int                    # stones delivered by a complete execution
    work_xy: tuple                 # where the robot starts working (observation point)
    drop_xy: tuple
    exit_xy: tuple                 # after release and backoff
    exposure: frozenset = frozenset()          # PAMI corridors touched while working
    blocks: frozenset = frozenset()            # objectives that become infeasible once this one is built

    @property
    def points(self):
        return objective_points(self.stones)


@dataclass
class DirectorConfig:
    horizon: int = 4
    p_base: float = 0.85                # success probability of an objective without history
    p_failure_factor: float = 0.5       # per failure recorded on the same quarry or zone
    opponent_radius_m: float = 0.60     # an opponent this close to the work or drop site
    p_opponent: float = 0.40
    occupied_radius_m: float = 0.35     # an opponent this close is *on* the site: the robot cannot work there
    p_occupied: float = 0.05
    arrival_points: float = 10.0
    arrive_by_s: float = 97.0           # robot stopped inside the throne room by this time
    min_expected_gain: float = 0.5      # below this an objective is not worth leaving the throne room for
    pami_points: float = 5.0            # one PAMI in one opposing douve
    p_pami: float = 0.9                 # a PAMI whose way is clear scores (measured: 10 of 10 PAMI pairs when free)
    late_factor: float = 0.8
    throne_xy: tuple = (0.0, 1.30)
    log_candidates: int = 5


@dataclass
class Plan:
    sequence: list                      # objective ids in execution order
    expected_points: float
    end_s: float                        # projected time the robot is home
    candidates: list = field(default_factory=list)   # explanation table
    reason: str = ""


class Director:
    def __init__(self, objectives, durations: DurationModel, corridors: PamiCorridors | None = None,
                 config: DirectorConfig | None = None):
        self.objectives = list(objectives)
        self.durations = durations
        self.corridors = corridors or PamiCorridors()
        self.cfg = config or DirectorConfig()
        self.done: set = set()
        self.failed: dict = {}           # oid -> failures
        self.unavailable: set = set()    # quarry observed empty / unreachable

    # -- bookkeeping -----------------------------------------------------------------------------------------------
    def mark_done(self, oid):
        self.done.add(oid)

    def mark_failed(self, oid, unavailable=False):
        self.failed[oid] = self.failed.get(oid, 0) + 1
        if unavailable:
            self.unavailable.add(oid)

    def blocked_by_history(self, obj):
        return any(obj.oid in o.blocks for o in self.objectives if o.oid in self.done)

    # -- model ---------------------------------------------------------------------------------------------------------
    def p_success(self, obj, opponents=()):
        p = self.cfg.p_base * (self.cfg.p_failure_factor ** self.failed.get(obj.oid, 0))
        for ox, oy in opponents:
            d = min(math.dist((ox, oy), obj.work_xy), math.dist((ox, oy), obj.drop_xy))
            if d < self.cfg.occupied_radius_m:
                return p * self.cfg.p_occupied
            if d < self.cfg.opponent_radius_m:
                return p * self.cfg.p_opponent
        return p

    def duration_s(self, obj, from_xy):
        dist = math.dist(from_xy, obj.work_xy) * 1.3          # routed, not straight
        total = 0.0
        for i, kind in enumerate(obj.legs):
            total += self.durations.cycle_s(kind, dist if i == 0 else 0.0)
        return total

    def net_value(self, obj, t_exit, opponents=()):
        """Points an objective adds on its own, minus the PAMI points its late exit costs (for the start/abort checks)."""
        gain = self.p_success(obj, opponents) * obj.points
        loss = 0.0
        for _ in obj.exposure:
            full = self.cfg.pami_points * self.cfg.p_pami
            if t_exit > self.corridors.latest_clear_s:
                loss += full
            elif t_exit > self.corridors.clear_by_s:
                loss += full * (1 - self.cfg.late_factor)
        return gain - loss

    def _return_end(self, t_exit, exit_xy):
        return t_exit + self.durations.return_s(math.dist(exit_xy, self.cfg.throne_xy))

    # -- search --------------------------------------------------------------------------------------------------------
    def plan(self, now: float, from_xy, opponents=(), exclude=()) -> Plan:
        avail = [o for o in self.objectives if o.oid not in self.done and o.oid not in self.unavailable
                 and o.oid not in exclude and not self.blocked_by_history(o)]
        probs = {o.oid: self.p_success(o, opponents) for o in avail}
        avail = [o for o in avail if probs[o.oid] * o.points >= self.cfg.min_expected_gain]
        results = []
        corridors = ("far", "near")

        def pami_term(last_exit):
            v = 0.0
            for c in corridors:
                t = last_exit.get(c)
                if t is None or t <= self.corridors.clear_by_s:
                    v += self.cfg.pami_points * self.cfg.p_pami
                elif t <= self.corridors.latest_clear_s:
                    v += self.cfg.pami_points * self.cfg.p_pami * self.cfg.late_factor
            return v

        def extend(t, pos, seq, value, last_exit, tail=0.0):
            # ``t`` is the last release (a cycle is measured release -> release, so it already contains the clearing
            # manoeuvre that precedes the next approach); ``tail`` is the clearing time still to spend before going home.
            arrive = self._return_end(t + tail, pos)    # the empty extension: go home from where we are
            ok_home = arrive <= self.cfg.arrive_by_s
            total = value + pami_term(last_exit) + (self.cfg.arrival_points if ok_home else 0.0)
            results.append((total, arrive, tuple(o.oid for o in seq), ok_home))
            if len(seq) >= self.cfg.horizon:
                return
            for o in avail:
                if o in seq or any(o.oid in s.blocks for s in seq):      # a built wall makes o unworkable
                    continue
                t_rel = t + self.duration_s(o, pos)
                tail_o = self.durations.exit_s(o.legs[-1])
                t_exit = t_rel + tail_o
                if self._return_end(t_exit, o.exit_xy) > self.cfg.arrive_by_s:
                    continue
                leaving = {**last_exit, **{c: t_exit for c in o.exposure}}
                extend(t_rel, o.exit_xy, seq + [o], value + probs[o.oid] * o.points, leaving, tail_o)

        extend(now, from_xy, [], 0.0, {}, 0.0)
        # Equal value: keep the order the plan was tuned for (neighbouring walls one after the other: the reference order
        # measured ~3 s faster on the first move and ~2 s per hop than the model's distance term can tell).
        rank = {o.oid: i for i, o in enumerate(self.objectives)}
        results.sort(key=lambda r: (-round(r[0], 1), tuple(rank[i] for i in r[2]), r[1]))
        best = results[0]
        table = [{"sequence": list(r[2]), "expected_points": round(r[0], 2), "home_s": round(r[1], 1), "home_in_time": r[3]}
                 for r in results[: self.cfg.log_candidates]]
        reason = ("no feasible objective: return" if not best[2] else
                  f"best of {len(results)} sequences, {len(avail)} candidate objectives")
        return Plan(list(best[2]), best[0], best[1], table, reason)
