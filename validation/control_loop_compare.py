"""Compare instrumented runs of validation/control_loop_matches.py (one column per label).

    .venv/bin/python validation/control_loop_compare.py e0-before-mirror e1-physics-poll [--markdown]

Loop statistics come from each controller's ``loop`` log events (one per command), so they do not depend on the
metrics file; transport statistics come from ``<team>.metrics.json`` when present.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensor_foundations.timing import summarise  # noqa: E402

TEAMS = ("yellow", "blue")


def kind_events(log: Path, kind: str):
    out = []
    if not log.exists():
        return out
    needle = f'"kind":"{kind}"'
    for line in log.read_text().splitlines():
        if needle in line.replace(" ", ""):
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


def estimate_periods(log: Path):
    """Legacy logs (no ``loop`` events): intervals between ``estimate`` lines, written every 0.05 s of match time
    or every tick when the tick is longer (the method of docs/control-loop-rate-oscillation.md)."""
    ev = kind_events(log, "estimate")
    return [b.get("match_t", b["t"]) - a.get("match_t", a["t"]) for a, b in zip(ev, ev[1:])]


def loop_events(log: Path):
    out = []
    if not log.exists():
        return out
    for line in log.read_text().splitlines():
        if '"kind":"loop"' not in line.replace(" ", ""):
            continue
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def command_reversals(path: Path):
    """Translation / rotation command reversals over a match (consecutive commands pointing in opposite
    directions, both above 3 cm/s or 0.1 rad/s): the signature of oscillation around a target.  Uses the
    per-tick ``loop`` events when present, else the (sparser) ``estimate`` lines of older logs."""
    loops, ests = [], []
    if not path.exists():
        return None
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        e = json.loads(line)
        kind = e.get("event") or e.get("kind")
        if kind == "loop":
            loops.append(e.get("cmd"))
        elif kind == "estimate":
            ests.append(e.get("cmd"))
    cmds = [c for c in (loops or ests) if c]
    trans = turn = 0
    for a, b in zip(cmds, cmds[1:]):
        if math.hypot(a[0], a[1]) > 0.03 and math.hypot(b[0], b[1]) > 0.03 and a[0] * b[0] + a[1] * b[1] < 0:
            trans += 1
        if abs(a[2]) > 0.1 and abs(b[2]) > 0.1 and a[2] * b[2] < 0:
            turn += 1
    return trans, turn


def run_metrics(run_dir: Path) -> dict:
    row = {}
    perf_lines = []
    if (run_dir / "perf.jsonl").exists():
        perf_lines = [json.loads(x) for x in (run_dir / "perf.jsonl").read_text().splitlines() if x.strip()]
    running = [x for x in perf_lines if x.get("started") and not x.get("ended")]
    if running:
        row["fps"] = summarise([x["fps"] for x in running])["mean"]
        if all("sim_advance_s" in x for x in running[1:]):
            row["sim/real"] = summarise([x["sim_advance_s"] for x in running[1:]])["mean"]
        elif len(running) > 1:  # perf log of the untouched checkout: no per-second advance, use the totals
            row["sim/real"] = (running[-1]["sim_s"] - running[0]["sim_s"]) / max(1e-9, running[-1]["wall_s"] - running[0]["wall_s"])
        if not all("perf" in x for x in running):
            running = []  # no per-probe section in that format
        for key in ("force_draws", "draws", "frames", "physics_ticks"):
            if running:
                row[key + "/s"] = summarise([x["perf"].get(key, 0) for x in running])["mean"]
        for key in ("physics_gap_ms", "frame_ms", "force_draw_ms.capture", "bridge_poll_gap_ms.yellow",
                    "cmd_apply_sim_ms.yellow", "cmd_apply_ms.yellow"):
            vals = [x["perf"][key]["p95"] for x in running if isinstance(x["perf"].get(key), dict) and x["perf"][key].get("n")]
            if vals:
                row[key + " p95"] = sorted(vals)[len(vals) // 2]
    for team in TEAMS:
        rev = command_reversals(run_dir / f"{team}.jsonl")
        if rev:
            row[f"{team} command reversals trans/rot per match"] = rev
        fixes = [e for e in kind_events(run_dir / f"{team}.jsonl", "landmark_fix") if e.get("accepted")]
        if fixes:
            corr = [1000 * math.hypot(e["x"] - e["prior"][0], e["y"] - e["prior"][1]) for e in fixes]
            c = summarise(corr)
            row[f"{team} LiDAR fix correction p50/p95 mm"] = (c.get("p50"), c.get("p95"))
        events = loop_events(run_dir / f"{team}.jsonl")
        if not events:
            periods = estimate_periods(run_dir / f"{team}.jsonl")
            if periods:
                p = summarise([1000 * x for x in periods])
                row[f"{team} loop sim p50/p95 ms (estimate lines)"] = (p.get("p50"), p.get("p95"))
            continue
        walls = [b["wall"] - a["wall"] for a, b in zip(events, events[1:])]
        sims = [b["t"] - a["t"] for a, b in zip(events, events[1:])]
        ages = [e["t"] - e["pose_t"] for e in events if e.get("pose_t") is not None]
        rtt = [e["bridge_ms"] for e in events]
        w, s, a, r = summarise([1000 * x for x in walls]), summarise([1000 * x for x in sims]), summarise([1000 * x for x in ages]), summarise(rtt)
        row[f"{team} loop Hz (real)"] = 1000.0 / w["mean"] if w.get("n") else math.nan
        row[f"{team} loop real p50/p95/p99 ms"] = (w.get("p50"), w.get("p95"), w.get("p99"))
        row[f"{team} loop Hz (sim)"] = 1000.0 / s["mean"] if s.get("n") else math.nan
        row[f"{team} loop sim p95 ms"] = s.get("p95")
        row[f"{team} bridge RTT p50/p95 ms"] = (r.get("p50"), r.get("p95"))
        row[f"{team} pose age p50/p95 ms"] = (a.get("p50"), a.get("p95"))
        m = run_dir / f"{team}.metrics.json"
        if m.exists():
            tr = json.loads(m.read_text()).get("transport", {})
            lw = tr.get("lock_wait.drive", {})
            ss = tr.get("rtt.sensor_samples", {})
            row[f"{team} lock wait drive p50/p95 ms"] = (lw.get("p50"), lw.get("p95"))
            row[f"{team} rtt sensor_samples p50 ms"] = ss.get("p50")
    summary = run_dir.parent / "summary.json"
    return row


def label_rows(base: Path, label: str):
    runs = sorted((base / label).glob("run_*"))
    rows = [run_metrics(r) for r in runs]
    scores = []
    summary = base / label / "summary.json"
    if summary.exists():
        for r in json.loads(summary.read_text())["runs"]:
            if r.get("score"):
                scores.append((r["score"].get("yellow"), r["score"].get("blue")))
    return rows, scores


def median_row(rows):
    """Per-metric median over the runs of a label (tuples element-wise)."""
    out = {}
    keys = []
    for row in rows:
        keys += [k for k in row if k not in keys]
    def med(values):
        values = sorted(v for v in values if isinstance(v, (int, float)) and not (isinstance(v, float) and math.isnan(v)))
        if not values:
            return None
        n = len(values)
        return values[n // 2] if n % 2 else 0.5 * (values[n // 2 - 1] + values[n // 2])
    for k in keys:
        vals = [r[k] for r in rows if k in r]
        if vals and isinstance(vals[0], tuple):
            out[k] = tuple(med([v[i] for v in vals if v is not None]) for i in range(len(vals[0])))
        else:
            out[k] = med(vals)
    if rows:
        out["runs"] = len(rows)
    return out


def fmt(v):
    if isinstance(v, tuple):
        return "/".join(fmt(x) for x in v)
    if isinstance(v, float):
        return f"{v:.1f}" if abs(v) >= 1 else f"{v:.2f}"
    return "—" if v is None else str(v)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("labels", nargs="+")
    ap.add_argument("--base", default=str(ROOT / "runs" / "control-loop"))
    ap.add_argument("--run", type=int, default=None, help="show only this run index (default: median over all runs)")
    args = ap.parse_args(argv)
    base = Path(args.base)
    cols = {}
    keys = []
    for label in args.labels:
        rows, scores = label_rows(base, label)
        row = rows[args.run] if args.run is not None and rows else median_row(rows)
        row = {"scores (Y,B)": " ".join(f"{y}-{b}" for y, b in scores), **row}
        cols[label] = row
        for k in row:
            if k not in keys:
                keys.append(k)
    print("| metric | " + " | ".join(args.labels) + " |")
    print("|---|" + "---|" * len(args.labels))
    for k in keys:
        print(f"| {k} | " + " | ".join(fmt(cols[l].get(k)) for l in args.labels) + " |")


if __name__ == "__main__":
    main()
