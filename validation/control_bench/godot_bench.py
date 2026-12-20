"""Run and analyse the Godot maneuver bench (CONTROL-LOOP-STABILITY-001).

    .venv/bin/python -m validation.control_bench.godot_bench run --label after --rates 8 15 30 60 \\
        --delays none laggy --modes dual idle --profiles nominal
    .venv/bin/python -m validation.control_bench.godot_bench analyse --label after

Each run is one 100 s match through match_supervisor.py (dashboard on, both teams' cameras on) where each robot
program (godot_maneuvers.py) loops over the maneuver sequence at the imposed rate.  ``idle`` = the blue robot
stands still with no program (solo), ``dual`` = both robots run the bench.  Ground truth comes from the evaluation
probe of the yellow program (both robots), used here only.

Results: ``runs/control-bench-godot/<label>/<condition>/`` (logs, truth, perf) and ``<label>/bench.json`` / ``.md``.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from autonomy.geometry import wrap  # noqa: E402
from match_sdk.frames import world_to_team, world_yaw_to_team  # noqa: E402
from sensor_foundations.timing import summarise  # noqa: E402
from validation.control_bench.svg import line_chart  # noqa: E402

DELAYS = {"none": dict(latency=0.0, latency_jitter=0.0, jitter=0.0),
          "laggy": dict(latency=0.04, latency_jitter=0.02, jitter=0.3)}
BASE_SENSOR_CONFIG = ROOT / "examples" / "configs" / "stack-fast-mirror-nominal.json"


def condition_name(profile, mode, rate, delay):
    return f"{profile}_{mode}_{rate:g}hz_{delay}"


def run_condition(out: Path, profile, mode, rate, delay, port, loop_args):
    out.mkdir(parents=True, exist_ok=True)
    sensor = json.loads(BASE_SENSOR_CONFIG.read_text())
    sensor["simulation"]["dynamics_profile"] = profile
    (out / "sensor_config.json").write_text(json.dumps(sensor, indent=1))
    d = DELAYS[delay]

    def program(team):
        cmd = [sys.executable, "-m", "validation.control_bench.godot_maneuvers", "--team", team, "--rate", str(rate),
               "--jitter", str(d["jitter"]), "--latency", str(d["latency"]), "--latency-jitter", str(d["latency_jitter"]),
               "--log", str(out / f"{team}.jsonl"), "--metrics", str(out / f"{team}.metrics.json")]
        if team == "yellow":
            cmd += ["--truth", str(out / "truth.jsonl")]
        return cmd

    cfg = {"mode": mode, "yellow": program("yellow"), "blue": program("blue") if mode == "dual" else None,
           "command_port": port, "camera_port": port - 1, "supervisor_port": port + 4,
           "headless": False, "dashboard": True, "final_score": False,
           "godot_args": ["--evaluation", f"--perf-log={out / 'perf.jsonl'}", *loop_args],
           "startup_timeout_wall_s": 90, "match_timeout_wall_s": 400,
           "sensor_config": str(out / "sensor_config.json")}
    (out / "supervisor.json").write_text(json.dumps(cfg, indent=1))
    proc = subprocess.run([sys.executable, str(ROOT / "match_supervisor.py"), str(out / "supervisor.json")], cwd=ROOT,
                          capture_output=True, text=True, timeout=600)
    (out / "supervisor.out").write_text(proc.stdout + "\n--- stderr ---\n" + proc.stderr)
    return proc.returncode


# -- analysis -----------------------------------------------------------------------------------------------------------
def read_jsonl(path: Path):
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def truth_track(truth, team):
    """[(t, x, y, yaw)] in the team frame (yellow robot = 'robot', blue = 'opponent')."""
    key = "robot" if team == "yellow" else "opponent"
    out = []
    for s in truth:
        if key not in s:
            continue
        x, y, yaw = s[key][0], s[key][1], s[key][2]
        tx, ty, _ = world_to_team((x, y, 0.0), team)
        out.append((s["t"], tx, ty, world_yaw_to_team(yaw, team)))
    return out


def at(track, t):
    lo, hi = 0, len(track) - 1
    if not track:
        return None
    while lo < hi:
        mid = (lo + hi) // 2
        if track[mid][0] < t:
            lo = mid + 1
        else:
            hi = mid
    return track[lo]


def analyse_team(cond_dir: Path, team: str):
    events = read_jsonl(cond_dir / f"{team}.jsonl")
    truth = truth_track(read_jsonl(cond_dir / "truth.jsonl"), team)
    loops = [e for e in events if e.get("kind") == "loop"]
    starts = {(e["cycle"], e["name"]): e for e in events if e.get("kind") == "maneuver_start"}
    rows = []
    for end in (e for e in events if e.get("kind") == "maneuver_end"):
        start = starts.get((end["cycle"], end["name"]))
        if start is None:
            continue
        gx, gy, gyaw = end["goal"]
        tol, ytol = start["pos_tolerance"], start["yaw_tolerance"]
        seg = [e for e in loops if start["t"] <= e["t"] <= end["t"]]
        # Command reversals once close (estimate within 5 tolerances): oscillation around the goal.
        reversals, last = 0, 0
        wrev, wlast = 0, 0
        for e in seg:
            d = math.hypot(gx - e["x"], gy - e["y"])
            if d > 5 * tol and abs(wrap(gyaw - e["yaw"])) > 5 * ytol:
                continue
            c, s = math.cos(e["yaw"]), math.sin(e["yaw"])
            wx, wy = e["cmd"][0] * c - e["cmd"][1] * s, e["cmd"][0] * s + e["cmd"][1] * c
            proj = wx * (gx - e["x"]) + wy * (gy - e["y"])
            sign = (proj > 1e-4) - (proj < -1e-4)
            if sign and last and sign != last:
                reversals += 1
            last = sign or last
            ws = (e["cmd"][2] > 1e-3) - (e["cmd"][2] < -1e-3)
            if ws and wlast and ws != wlast:
                wrev += 1
            wlast = ws or wlast
        row = {"team": team, "name": end["name"], "cycle": end["cycle"], "done": end["done"],
               "duration": end["duration"], "reversals": reversals, "turn_reversals": wrev,
               "estimate_error_m": math.hypot(end["estimate"][0] - gx, end["estimate"][1] - gy),
               "pos_tolerance": tol, "yaw_tolerance": ytol}
        tr = at(truth, end["t"]) if truth else None
        if tr is not None:
            row["truth_error_m"] = math.hypot(tr[1] - gx, tr[2] - gy)
            row["truth_error_rad"] = abs(wrap(tr[3] - gyaw))
            row["localisation_error_m"] = math.hypot(tr[1] - end["estimate"][0], tr[2] - end["estimate"][1])
            seg_truth = [p for p in truth if start["t"] <= p[0] <= end["t"]]
            if seg_truth:
                sx, sy = seg_truth[0][1], seg_truth[0][2]
                L = math.hypot(gx - sx, gy - sy)
                if L > 0.02:
                    ux, uy = (gx - sx) / L, (gy - sy) / L
                    row["overshoot_m"] = max(0.0, max((p[1] - gx) * ux + (p[2] - gy) * uy for p in seg_truth))
        rows.append(row)
    w = [b["wall"] - a["wall"] for a, b in zip(loops, loops[1:])]
    s = [b["t"] - a["t"] for a, b in zip(loops, loops[1:])]
    timing = {"loop_hz_real": 1.0 / (sum(w) / len(w)) if w else None,
              "loop_hz_sim": 1.0 / (sum(s) / len(s)) if s and sum(s) > 0 else None,
              "loop_real_ms": summarise([1000 * x for x in w]), "loop_sim_ms": summarise([1000 * x for x in s]),
              "bridge_ms": summarise([e["bridge_ms"] for e in loops]),
              "pose_age_ms": summarise([1000 * (e["t"] - e["pose_t"]) for e in loops if e.get("pose_t") is not None])}
    return rows, timing


def analyse(base: Path):
    out = {}
    for cond_dir in sorted(p for p in base.iterdir() if p.is_dir()):
        teams = ["yellow"] + (["blue"] if (cond_dir / "blue.jsonl").exists() else [])
        res = {}
        for team in teams:
            rows, timing = analyse_team(cond_dir, team)
            res[team] = {"maneuvers": rows, "timing": timing}
        perf = [json.loads(x) for x in (cond_dir / "perf.jsonl").read_text().splitlines()] if (cond_dir / "perf.jsonl").exists() else []
        running = [x for x in perf if x.get("started") and not x.get("ended")]
        res["perf"] = {"fps": summarise([x["fps"] for x in running]).get("mean"),
                       "sim_per_wall": summarise([x.get("sim_advance_s", 0) for x in running[1:]]).get("mean")}
        out[cond_dir.name] = res
    return out


def median_mm(rows, key):
    vals = sorted(r[key] for r in rows if key in r)
    return 1000 * vals[len(vals) // 2] if vals else math.nan


def summary_table(result):
    lines = ["| condition | team | loop Hz real/sim | bridge p95 ms | maneuvers | converged | reversals/maneuver | "
             "median error estimate→goal / truth→goal / truth→estimate (mm) | max overshoot (mm) | fps | sim/real |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for cond, res in result.items():
        for team in ("yellow", "blue"):
            if team not in res:
                continue
            rows, timing = res[team]["maneuvers"], res[team]["timing"]
            if not rows:
                continue
            n = len(rows)
            conv = sum(r["done"] for r in rows) / n
            rev = sum(r["reversals"] + r["turn_reversals"] for r in rows) / n
            med = "/".join(f"{median_mm(rows, k):.1f}" for k in ("estimate_error_m", "truth_error_m", "localisation_error_m"))
            os_ = max((r.get("overshoot_m", 0.0) for r in rows), default=0.0) * 1000
            hz = f"{timing['loop_hz_real'] or 0:.1f}/{timing['loop_hz_sim'] or 0:.1f}"
            # With injected delay the commands leave from a sender thread: the tick only measures the enqueue.
            bp95 = timing['bridge_ms'].get('p95', math.nan)
            bridge = "async" if bp95 < 0.5 else f"{bp95:.1f}"
            lines.append(f"| {cond} | {team} | {hz} | {bridge} | {n} | "
                         f"{100 * conv:.0f} % | {rev:.2f} | {med} | {os_:.0f} | {res['perf']['fps'] or 0:.0f} | "
                         f"{res['perf']['sim_per_wall'] or 0:.2f} |")
    return "\n".join(lines)


def per_maneuver_table(result):
    agg = {}
    for cond, res in result.items():
        for team in ("yellow", "blue"):
            for r in res.get(team, {}).get("maneuvers", []):
                agg.setdefault(r["name"], []).append(r)
    lines = ["| maneuver | n | converged | mean time (s) | reversals | median error estimate→goal / truth→goal / "
             "truth→estimate (mm) | tolerance (mm) |",
             "|---|---|---|---|---|---|---|"]
    for name, rows in agg.items():
        done = [r for r in rows if r["done"]]
        errs = "/".join(f"{median_mm(rows, k):.1f}" for k in ("estimate_error_m", "truth_error_m", "localisation_error_m"))
        lines.append(f"| {name} | {len(rows)} | {100 * len(done) / len(rows):.0f} % | "
                     f"{(sum(r['duration'] for r in done) / len(done)) if done else math.nan:.2f} | "
                     f"{sum(r['reversals'] + r['turn_reversals'] for r in rows) / len(rows):.2f} | "
                     f"{errs} | {1000 * rows[0]['pos_tolerance']:g} |")
    return "\n".join(lines)


def plot_condition(cond_dir: Path, out: Path):
    truth = read_jsonl(cond_dir / "truth.jsonl")
    files = []
    for team in ("yellow", "blue"):
        tr = truth_track(truth, team)
        if not tr:
            continue
        events = read_jsonl(cond_dir / f"{team}.jsonl")
        est = [(e["x"], e["y"]) for e in events if e.get("kind") == "loop"]
        name = f"godot_path_{cond_dir.name}_{team}.svg"
        (out / name).write_text(line_chart([("truth", [(p[1], p[2]) for p in tr]), ("estimate", est)],
                                           title=f"{cond_dir.name} {team}: path (team frame)", xlabel="x (m)",
                                           ylabel="y (m)", equal_aspect=True))
        files.append(name)
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--label", required=True)
    r.add_argument("--rates", type=float, nargs="+", default=[8, 15, 30, 60])
    r.add_argument("--delays", nargs="+", default=["none", "laggy"], choices=list(DELAYS))
    r.add_argument("--modes", nargs="+", default=["dual", "idle"], choices=["dual", "idle"])
    r.add_argument("--profiles", nargs="+", default=["nominal"])
    r.add_argument("--loop-arg", action="append", default=[], help="simulator loop-timing override, e.g. --loop-arg=--dashboard-hz=0")
    r.add_argument("--port", type=int, default=9566)
    a = sub.add_parser("analyse")
    a.add_argument("--label", required=True)
    a.add_argument("--plots", action="store_true")
    for p in (r, a):
        p.add_argument("--base", default=str(ROOT / "runs" / "control-bench-godot"))
    args = ap.parse_args(argv)
    base = Path(args.base) / args.label
    if args.cmd == "run":
        for profile in args.profiles:
            for mode in args.modes:
                for rate in args.rates:
                    for delay in args.delays:
                        name = condition_name(profile, mode, rate, delay)
                        t0 = time.monotonic()
                        rc = run_condition(base / name, profile, mode, rate, delay, args.port, args.loop_arg)
                        print(json.dumps({"condition": name, "rc": rc, "wall_s": round(time.monotonic() - t0)}), flush=True)
    result = analyse(base)
    (base / "bench.json").write_text(json.dumps(result, indent=1, default=str))
    md = ["# Godot maneuver bench — " + args.label, "", summary_table(result), "", "## By maneuver", "",
          per_maneuver_table(result), ""]
    if getattr(args, "plots", False):
        files = []
        for cond_dir in sorted(p for p in base.iterdir() if p.is_dir()):
            files += plot_condition(cond_dir, base)
        md += ["## Paths", ""] + [f"* [{f}]({f})" for f in files]
    (base / "bench.md").write_text("\n".join(md))
    print("\n".join(md))
    return 0


if __name__ == "__main__":
    sys.exit(main())
