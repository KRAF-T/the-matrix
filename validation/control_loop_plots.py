"""Plots of the instrumented mirror matches (CONTROL-LOOP-STABILITY-001), dependency-free SVG.

    .venv/bin/python validation/control_loop_plots.py --before before-mirror --after after-mirror \
        --instrumented-before e0-before-mirror --out docs/control-loop-stability/matches

* ``loop_period_cdf.svg``: cumulative distribution of the controller loop period, real time and simulated time
  (instrumented runs only: the untouched checkout logs no per-tick wall clock).
* ``command_<label>.svg``: commanded speed along the robot axes during the first ALIGNMENT phase of run 1 of each
  label: sign flips near the goal are the oscillation.
* ``scores.svg``: final scores per run, before vs after.

Ground truth is not used here; every quantity comes from the controllers' own logs and the simulator perf log.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from validation.control_bench.svg import line_chart  # noqa: E402


def events(path: Path):
    out = []
    if path.exists():
        for line in path.read_text().splitlines():
            if line.strip():
                out.append(json.loads(line))
    return out


def kind(e):
    return e.get("event") or e.get("kind")


def cdf(values):
    values = sorted(values)
    n = len(values)
    step = max(1, n // 400)
    return [(v, (i + 1) / n) for i, v in enumerate(values)][::step]


def loop_periods(run_dir: Path, team="yellow"):
    loops = [e for e in events(run_dir / f"{team}.jsonl") if kind(e) == "loop"]
    wall = [1000 * (b["wall"] - a["wall"]) for a, b in zip(loops, loops[1:])]
    sim = [1000 * (b["t"] - a["t"]) for a, b in zip(loops, loops[1:])]
    return wall, sim


def alignment_commands(run_dir: Path, team="yellow"):
    """(t, vx, vy, wz) of the controller commands during the first ALIGNMENT phase."""
    ev = events(run_dir / f"{team}.jsonl")
    start = end = None
    for e in ev:
        if kind(e) == "transition":
            if e["state"] == "ALIGNMENT" and start is None:
                start = e["t"]
            elif start is not None and e.get("previous") == "ALIGNMENT":
                end = e["t"]
                break
    if start is None:
        return [], (0, 0)
    end = end if end is not None else start + 10
    source = [e for e in ev if kind(e) == "loop"] or [e for e in ev if kind(e) == "estimate"]
    return [(e["t"], *e["cmd"]) for e in source if e.get("cmd") and start - 0.5 <= e["t"] <= end + 0.5], (start, end)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=str(ROOT / "runs" / "control-loop"))
    ap.add_argument("--before", default="before-mirror")
    ap.add_argument("--after", default="after-mirror")
    ap.add_argument("--instrumented-before", default="e0-before-mirror")
    ap.add_argument("--run", type=int, default=1)
    ap.add_argument("--out", default=str(ROOT / "docs" / "control-loop-stability" / "matches"))
    args = ap.parse_args(argv)
    base, out = Path(args.base), Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    series_w, series_s = [], []
    for label in (args.instrumented_before, args.after):
        runs = sorted((base / label).glob("run_*"))
        if not runs:
            continue
        wall, sim = loop_periods(runs[0])
        if wall:
            series_w.append((f"{label} (real)", cdf(wall)))
            series_s.append((f"{label} (sim)", cdf(sim)))
    if series_w:
        (out / "loop_period_cdf.svg").write_text(line_chart(
            series_w + series_s, title="Controller loop period, yellow, mirror match (CDF)",
            xlabel="period (ms)", ylabel="fraction of ticks", xlim=(0, 200), ylim=(0, 1)))

    for label in (args.before, args.after):
        run = base / label / f"run_{args.run}"
        cmds, (t0, t1) = alignment_commands(run)
        if not cmds:
            continue
        (out / f"command_{label}.svg").write_text(line_chart(
            [("vx (m/s)", [(c[0], c[1]) for c in cmds]), ("vy (m/s)", [(c[0], c[2]) for c in cmds]),
             ("wz/10 (rad/s)", [(c[0], c[3] / 10) for c in cmds])],
            title=f"{label} run {args.run}: commands in the first ALIGNMENT ({t0:.1f}-{t1:.1f} s, sim)",
            xlabel="simulated time (s)", ylabel="command", hlines=[(0.0, "")]))

    score_series = []
    for label in (args.before, args.after):
        summary = base / label / "summary.json"
        if not summary.exists():
            continue
        runs = [r for r in json.loads(summary.read_text())["runs"] if r.get("score")]
        for team in ("yellow", "blue"):
            score_series.append((f"{label} {team}", [(i, r["score"][team]) for i, r in enumerate(runs)]))
    if score_series:
        (out / "scores.svg").write_text(line_chart(score_series, title="Mirror match scores (partial scoring)",
                                                   xlabel="run", ylabel="points", ylim=(0, 50)))
    print("\n".join(sorted(p.name for p in out.glob("*.svg"))))


if __name__ == "__main__":
    main()
