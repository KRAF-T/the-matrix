"""Instrumented matches for CONTROL-LOOP-STABILITY-001: mirror (both robots active) or solo (blue idle).

Each run launches ``match_supervisor.py`` with the dashboard, the simulator perf log (``--perf-log=``) and both
controllers writing their decision log and their timing summary (``--metrics``).  Results go to
``<out>/<label>/run_<i>/`` and a ``summary.json`` aggregates scores, frame rate, simulated/real ratio, loop
periods (real and simulated), bridge round trips, lock waits and pose age.

    .venv/bin/python validation/control_loop_matches.py --label before --runs 5
    .venv/bin/python validation/control_loop_matches.py --label solo --mode idle --runs 1

Real time and simulated time are reported separately (``*_wall_ms`` / ``*_sim_ms``).  Ground truth is only used by
the supervisor's final scoring, never by the controllers.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sensor_foundations.timing import summarise  # noqa: E402

TEAMS = ("yellow", "blue")


def supervisor_config(run_dir: Path, args) -> dict:
    def program(team):
        cmd = [sys.executable, "-m", "autonomy.program", "--config", args.strategy_config,
               "--log", str(run_dir / f"{team}.jsonl")]
        if not args.legacy_program:
            cmd += ["--metrics", str(run_dir / f"{team}.metrics.json")]
        return cmd
    return {
        "mode": "dual" if args.mode == "dual" else "idle",
        "yellow": program("yellow"),
        "blue": program("blue") if args.mode == "dual" else None,
        "command_port": args.port, "camera_port": args.port - 1, "supervisor_port": args.port + 4,
        "headless": False, "dashboard": True,
        "engine_args": args.engine_arg,
        "godot_args": [f"--perf-log={run_dir / 'perf.jsonl'}", *args.godot_arg],
        "startup_timeout_wall_s": 90, "match_timeout_wall_s": 400,
        "sensor_config": args.sensor_config,
        "final_score": args.mode == "dual",
        "hold_after_match": args.hold and args.mode == "dual",
    }


def perf_summary(path: Path) -> dict:
    if not path.exists():
        return {}
    lines = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    running = [line for line in lines if line.get("started") and not line.get("ended")]
    if not running:
        return {"lines": len(lines)}
    out = {"seconds": len(running), "fps": summarise([line["fps"] for line in running]),
           "sim_per_wall": summarise([line.get("sim_advance_s", 0.0) for line in running[1:]])}
    # Counters per wall second, and the median of the per-second percentiles of each probe series.
    keys = set()
    for line in running:
        keys.update(line.get("perf", {}))
    for key in sorted(keys):
        values = [line["perf"].get(key) for line in running if key in line.get("perf", {})]
        if all(isinstance(v, (int, float)) for v in values):
            out[key + "_per_s"] = summarise(values)
        else:
            out[key] = {stat: summarise([v[stat] for v in values if v.get("n")]).get("p50")
                        for stat in ("mean", "p50", "p95", "p99", "max")}
    return out


def team_summary(run_dir: Path, team: str) -> dict:
    metrics_path = run_dir / f"{team}.metrics.json"
    if not metrics_path.exists():
        return {}
    m = json.loads(metrics_path.read_text())
    out = {"final_state": m.get("final_state"), "strategy": m.get("strategy"), "loop": m.get("loop", {}),
           "transport": {k: v for k, v in m.get("transport", {}).items()
                         if k.split(".")[-1] in ("drive", "stop", "sensor_samples", "status")},
           "sequence_gaps": m.get("sequence_gaps"), "pump_dropped": m.get("pump_dropped")}
    log = run_dir / f"{team}.jsonl"
    if log.exists():
        events = {}
        for line in log.read_text().splitlines():
            try:
                kind = json.loads(line).get("kind")
            except json.JSONDecodeError:
                continue
            if kind in ("rate_adapted", "landmark_fix", "state_timeout", "safe_stop", "abandon", "goal_timeout"):
                events[kind] = events.get(kind, 0) + 1
        out["events"] = events
    return out


def run_once(run_dir: Path, args) -> dict:
    run_dir.mkdir(parents=True, exist_ok=True)
    cfg = supervisor_config(run_dir, args)
    (run_dir / "supervisor.json").write_text(json.dumps(cfg, indent=1))
    started = time.monotonic()
    root = Path(args.root)
    proc = subprocess.run([sys.executable, str(root / "match_supervisor.py"), str(run_dir / "supervisor.json")],
                          cwd=root, capture_output=True, text=True, timeout=600)
    (run_dir / "supervisor.out").write_text(proc.stdout + "\n--- stderr ---\n" + proc.stderr)
    score = None
    for line in proc.stdout.splitlines():
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            continue
        if event.get("event") == "score":
            score = {k: v for k, v in event.items() if k not in ("event", "detail")}
    return {"returncode": proc.returncode, "wall_s": time.monotonic() - started, "score": score,
            "perf": perf_summary(run_dir / "perf.jsonl"),
            "teams": {team: team_summary(run_dir, team) for team in TEAMS}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", required=True)
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--mode", choices=("dual", "idle"), default="dual")
    ap.add_argument("--out", default=str(ROOT / "runs" / "control-loop"))
    ap.add_argument("--sensor-config", default=str(ROOT / "examples" / "configs" / "stack-fast-mirror-nominal.json"))
    ap.add_argument("--strategy-config", default="autonomy/configs/stack_fast.json")
    ap.add_argument("--engine-arg", action="append", default=[], help="Godot engine option, e.g. --disable-vsync")
    ap.add_argument("--godot-arg", action="append", default=[], help="extra simulator user argument")
    ap.add_argument("--port", type=int, default=9466)
    ap.add_argument("--root", default=str(ROOT), help="checkout to run (e.g. an untouched worktree of the previous code)")
    ap.add_argument("--hold", action="store_true", help="keep the window and final score shown until it is closed (dual mode)")
    ap.add_argument("--legacy-program", action="store_true", help="the checkout's autonomy.program has no --metrics")
    args = ap.parse_args(argv)
    out = Path(args.out) / args.label
    out.mkdir(parents=True, exist_ok=True)
    results = []
    for i in range(args.runs):
        result = run_once(out / f"run_{i}", args)
        results.append(result)
        y = result["teams"].get("yellow", {}).get("loop", {}).get("loop_wall_ms", {})
        print(json.dumps({"run": i, "rc": result["returncode"], "score": result["score"],
                          "fps": result["perf"].get("fps", {}).get("mean"),
                          "yellow_loop_wall_p50": y.get("p50")}), flush=True)
    (out / "summary.json").write_text(json.dumps({"args": vars(args), "runs": results}, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
