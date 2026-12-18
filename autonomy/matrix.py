"""Run the validation matrix sequentially and tabulate the metrics.

    python -m autonomy.matrix --out runs/matrix            # run everything
    python -m autonomy.matrix --out runs/matrix --report   # only rebuild report.md

Each run launches its own Godot instance (real time, ~105 s wall per match).
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLAN = [("stage_a", [0, 1, 2]), ("stage_b", [0, 1, 2, 3, 4]),
        ("stage_c_opponent", [0, 1]), ("stage_c_camera_occlusion", [0]), ("stage_c_sensor_loss", [0]),
        ("stage_c_traction", [0, 1]), ("stage_c_stress", [0, 1])]


def row(name, run):
    m = json.loads((run / "metrics.json").read_text()) if (run / "metrics.json").exists() else {}
    pe, he, al = m.get("position_error_m") or {}, m.get("heading_error_rad") or {}, m.get("alignment_before_grasp") or {}
    arr = m.get("arrival") or {}
    ours = m.get("our_stone") or {}
    timing = (m.get("timing") or {})
    def f(v, k=1000, d=1):
        return "-" if v is None else f"{v * k:.{d}f}"
    return {"run": name, "class": m.get("classification", "missing"), "grasp": m.get("grasp_success"),
            "placed": m.get("placement_success"), "zone": ",".join(ours.get("fully_in") or ours.get("zones") or []) or "-",
            "arrival": "full" if arr.get("fully_inside") else ("partial" if arr.get("partially_inside") else "no"),
            "t_done": f(m.get("completion_time_s"), 1, 1), "pos_mean_mm": f(pe.get("mean")), "pos_max_mm": f(pe.get("max")),
            "yaw_max_deg": f(he.get("max"), 57.2958, 2), "2sigma": f((m.get("uncertainty_consistency") or {}).get("fraction_error_within_2sigma"), 100, 0),
            "stone_err_mm": f(m.get("stone_estimate_error_m")), "align_lat_mm": f(al.get("lateral_m")), "align_fwd_mm": f(al.get("forward_error_m")),
            "collisions": m.get("collision_stall_events"), "opp_min_m": f(m.get("opponent_min_distance_m"), 1, 2),
            "tick_ms": f((timing.get("tick") or {}).get("mean_ms"), 1, 1),
            "first_failure": (m.get("first_failure") or {}).get("detail", "-")}


def report(out: Path):
    rows = [row(p.name, p) for p in sorted(out.iterdir()) if p.is_dir()]
    if not rows:
        return ""
    keys = list(rows[0])
    lines = ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
    lines += ["| " + " | ".join(str(r[k]) for k in keys) + " |" for r in rows]
    text = "\n".join(lines) + "\n"
    (out / "report.md").write_text(text)
    (out / "report.json").write_text(json.dumps(rows, indent=1))
    return text


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="runs/matrix")
    ap.add_argument("--only", nargs="*", help="config names to run")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--seeds", type=int, nargs="*", help="override the seeds of every config")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if not args.report:
        for cfg, seeds in PLAN:
            if args.only and cfg not in args.only:
                continue
            for seed in (args.seeds if args.seeds is not None else seeds):
                run = out / f"{cfg}_s{seed}"
                if (run / "metrics.json").exists():
                    continue
                if run.exists():
                    subprocess.run(["rm", "-rf", str(run)], check=True)
                cmd = [sys.executable, "-m", "autonomy.run", "--config", f"autonomy/configs/{cfg}.json", "--out", str(run),
                       "--seed", str(seed), "--launch-godot"]
                print(">>", " ".join(cmd), flush=True)
                subprocess.run(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=400)
                print(row(run.name, run), flush=True)
    print(report(out))


if __name__ == "__main__":
    main()
