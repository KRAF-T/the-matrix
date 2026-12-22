"""Fit the duration table on logged matches.

    .venv/bin/python -m autonomy.coordination.calibrate runs/mc-base/ref_stack__idle__s11 runs/... \
        --kind stack --out autonomy/coordination/measured_durations.json

Reads the controller log (``yellow.jsonl``: ``release``, ``transition``, ``selection`` and ``estimate`` events) of each
run; only matches whose strategy is the reference (or any) cycle executor are meaningful.  A cycle's duration is the
time between two successive releases (the first one counts from the start of the match), regressed on the distance the
robot had to cover to the work site; the return is regressed on its distance to the throne room.  Runs that are
disturbed on purpose (blocked, slipping) should not be mixed in: the online correction of the model handles them.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from .durations import ActionFit, DurationTable

START_XY = (0.0, 1.16)
THRONE_XY = (0.0, 1.30)


def _rows(path):
    out = []
    for line in Path(path).read_text().splitlines():
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def _pose_at(estimates, t):
    best = min(estimates, key=lambda e: abs(e["match_t"] - t))
    return best["x"], best["y"]


def _fit(points):
    """Least squares y = a + b x; falls back to the mean when x does not vary.  Returns (a, b, residual std)."""
    n = len(points)
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    sxx = sum((x - mx) ** 2 for x, _ in points)
    b = 0.0 if sxx < 1e-6 else sum((x - mx) * (y - my) for x, y in points) / sxx
    b = max(b, 0.0)
    a = my - b * mx
    res = [y - (a + b * x) for x, y in points]
    return a, b, math.sqrt(sum(r * r for r in res) / max(1, n - 2)) if n > 2 else 0.0


def collect(run_dirs, objectives):
    """objectives: {zone: work_xy}.  Returns ({kind: [(dist, seconds)]}, [(dist, return seconds)], [exit seconds by kind], [departure])."""
    cycles, returns, exits, departures = {}, [], {}, []
    for run in run_dirs:
        rows = _rows(Path(run) / "yellow.jsonl")
        est = [r for r in rows if r.get("kind") == "estimate"]
        if not est:
            continue
        releases = [r for r in rows if r.get("kind") == "release"]
        trans = [r for r in rows if r.get("kind") == "transition"]
        dep = next((r["t"] for r in trans if r["state"] == "TARGET_SELECTION"), None)
        if dep:
            departures.append(dep)
        prev_t, prev_xy = 0.0, START_XY
        for r in releases:
            zone, t = r["zone"], r["t"]
            work = objectives.get(zone)
            first_stone = r.get("level", 1) == 1
            kind = "stack" if objectives["_kind"] == "stack" else ("stone_first" if first_stone else "stone_follow")
            if work is not None:
                dist = math.dist(prev_xy, work) * 1.3 if kind != "stone_follow" else 0.0
                cycles.setdefault(kind, []).append((dist, t - prev_t))
            nxt = next((x["t"] for x in trans if x["t"] > t and x["state"] in ("TARGET_SELECTION", "APPROACH", "RETURN")), None)
            if nxt:
                exits.setdefault(kind, []).append(nxt - t)
            prev_t, prev_xy = t, _pose_at(est, t)
        ret = next((x for x in trans if x["state"] == "RETURN"), None)
        arr = next((x for x in trans if x["state"] == "SAFE_STOP" and "arrived" in x.get("reason", "")), None)
        if ret and arr:
            returns.append((math.dist(_pose_at(est, ret["t"]), THRONE_XY), arr["t"] - ret["t"]))
    return cycles, returns, exits, departures


def build_table(run_dirs, kind, objectives, base: DurationTable | None = None):
    base = base or DurationTable()
    objectives = {**objectives, "_kind": kind}
    cycles, returns, exits, departures = collect(run_dirs, objectives)
    table = DurationTable(cycle=dict(base.cycle), exit_s=dict(base.exit_s), return_=base.return_,
                          departure_s=base.departure_s, source=f"fitted on {len(list(run_dirs))} runs")
    report = {}
    for k, pts in cycles.items():
        if len(pts) >= 3:
            a, b, sd = _fit(pts)
            table.cycle[k] = ActionFit(round(a, 2), round(b, 2), len(pts))
            report[k] = {"n": len(pts), "fixed_s": round(a, 2), "per_m_s": round(b, 2), "residual_std_s": round(sd, 2)}
    for k, vals in exits.items():
        if vals:
            table.exit_s[k] = round(sum(vals) / len(vals), 2)
    if len(returns) >= 3:
        a, b, sd = _fit(returns)
        table.return_ = ActionFit(round(a, 2), round(b, 2), len(returns))
        report["return"] = {"n": len(returns), "fixed_s": round(a, 2), "per_m_s": round(b, 2), "residual_std_s": round(sd, 2)}
    if departures:
        table.departure_s = round(sum(departures) / len(departures), 2)
    return table, report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--kind", choices=("stack", "stone"), required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    # work sites of the reference plans, from the strategy itself (no simulator access)
    from ..config import _dataclass_from
    from ..stack_match import StackMatchStrategy, StackPlanConfig
    from ..full_match import FullMatchStrategy, PlanConfig
    from ..strategy import StrategyConfig
    if args.kind == "stack":
        strat = StackMatchStrategy(StrategyConfig(), lambda *_a, **_k: None, StackPlanConfig())
    else:
        strat = FullMatchStrategy(StrategyConfig(), lambda *_a, **_k: None, PlanConfig())
    objectives = {}
    for c in strat.plan.cycles:
        q = __import__("autonomy.field", fromlist=["quarry"]).quarry(c["quarry"])
        yaw = strat._approach_yaw(q)
        objectives[c["zone"]] = (q.center[0] - math.cos(yaw) * strat.cfg.observe_distance_m,
                                 q.center[1] - math.sin(yaw) * strat.cfg.observe_distance_m)
    table, report = build_table(args.runs, args.kind, objectives)
    print(json.dumps(report, indent=1))
    if args.out:
        Path(args.out).write_text(json.dumps(table.to_json(), indent=1))
        print("wrote", args.out)


if __name__ == "__main__":
    main()
