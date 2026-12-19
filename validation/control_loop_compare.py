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


def run_metrics(run_dir: Path) -> dict:
    row = {}
    perf_lines = []
    if (run_dir / "perf.jsonl").exists():
        perf_lines = [json.loads(x) for x in (run_dir / "perf.jsonl").read_text().splitlines() if x.strip()]
    running = [x for x in perf_lines if x.get("started") and not x.get("ended")]
    if running:
        row["fps"] = summarise([x["fps"] for x in running])["mean"]
        row["sim/real"] = summarise([x.get("sim_advance_s", 0.0) for x in running[1:]])["mean"]
        for key in ("force_draws", "draws", "frames", "physics_ticks"):
            row[key + "/s"] = summarise([x["perf"].get(key, 0) for x in running])["mean"]
        for key in ("physics_gap_ms", "frame_ms", "force_draw_ms.capture", "bridge_poll_gap_ms.yellow",
                    "cmd_apply_sim_ms.yellow", "cmd_apply_ms.yellow"):
            vals = [x["perf"][key]["p95"] for x in running if isinstance(x["perf"].get(key), dict) and x["perf"][key].get("n")]
            if vals:
                row[key + " p95"] = sorted(vals)[len(vals) // 2]
    for team in TEAMS:
        events = loop_events(run_dir / f"{team}.jsonl")
        if not events:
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
    ap.add_argument("--run", type=int, default=None, help="show only this run index (default: first run)")
    args = ap.parse_args(argv)
    base = Path(args.base)
    cols = {}
    keys = []
    for label in args.labels:
        rows, scores = label_rows(base, label)
        row = rows[args.run or 0] if rows else {}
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
