"""DISTRIBUTED-PERCEPTION-001 validation matrix: architectures x scenarios x seeds (sequential, real time).

    python -m beacons.matrix --out runs/dp_matrix              # run what is missing, then report
    python -m beacons.matrix --out runs/dp_matrix --report     # only rebuild report.md / report.json

Each run launches its own simulator (about 2 minutes wall per match).
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from beacons.analysis import analyse  # noqa: E402

# (scenario, architecture, config)
PLAN = [
    ("nominal", "inline", "dp_inline"),
    ("nominal", "distributed", "dp_distributed"),
    ("nominal", "onboard", "dp_onboard"),
    ("nominal", "distributed_pnp", "dp_distributed_pnp"),
    ("nominal", "distributed_immediate", "dp_distributed_immediate"),
    ("nominal", "distributed_slowcpu", "dp_distributed_slowcpu"),
    ("congested", "distributed", "dp_distributed_congested"),
    ("beacon_loss", "inline", "dp_inline_beacon_loss"),
    ("beacon_loss", "distributed", "dp_distributed_beacon_loss"),
    ("slip", "onboard", "dp_onboard_slip"),
    ("slip", "inline", "dp_inline_slip"),
    ("slip", "distributed", "dp_distributed_slip"),
    ("occlusion", "inline", "dp_inline_occlusion"),
    ("occlusion", "distributed", "dp_distributed_occlusion"),
]


def _g(d, *keys):
    for k in keys:
        d = (d or {}).get(k) if isinstance(d, dict) else None
    return d


def row(scenario, arch, cfg, seed, run: Path):
    m = analyse(run) if (run / "controller.jsonl").exists() else {}
    beacons = m.get("beacons") or {}
    ages = [b.get("age_ms") for b in beacons.values() if b.get("age_ms")]
    errs = [b.get("error_mm") for b in beacons.values() if b.get("error_mm")]
    used = sum((b.get("reasons") or {}).get("accepted", 0) + (b.get("reasons") or {}).get("relocalized", 0) for b in beacons.values())
    seen = sum(sum((b.get("reasons") or {}).values()) for b in beacons.values())
    return {"scenario": scenario, "arch": arch, "seed": seed, "class": m.get("classification", "missing"), "score": m.get("score"),
            "pose_mean_mm": _g(m, "pose_error_mm", "mean"), "pose_p95_mm": _g(m, "pose_error_mm", "p95"),
            "pose_max_mm": _g(m, "pose_error_mm", "max"), "yaw_p95_deg": _g(m, "yaw_error_deg", "p95"),
            "obs_seen": seen, "obs_used": used, "reloc": _g(m, "fixes", "relocalizations"),
            "longest_gap_s": _g(m, "fixes", "longest_gap_s"),
            "obs_err_p95_mm": max((e["p95"] for e in errs), default=None),
            "age_p50_ms": min((a["p50"] for a in ages), default=None), "age_p95_ms": max((a["p95"] for a in ages), default=None),
            "net_p50_ms": _g(m, "network", "net_delay_ms", "p50"), "net_p95_ms": _g(m, "network", "net_delay_ms", "p95"),
            "obs_kbps": _g(m, "network", "observation_kbps") if arch.startswith("distributed") else None,
            "video_kbps": m.get("video_equivalent_kbps"),
            "net_drops": (lambda e: None if not e else sum(v for k, v in e.items() if k.startswith("dropped_")))(_g(m, "network", "emulator")),
            "tick_mean_ms": _g(m, "controller", "tick_mean_ms"), "tick_max_ms": _g(m, "controller", "tick_max_ms"),
            "inline_ms": _g(m, "controller", "beacon_inline_mean_ms"),
            "releases_s": " ".join(str(t) for t in m.get("releases_s") or []) or None,
            "stop": None if not m.get("safe_stop") else f"{m['safe_stop'][0]} {m['safe_stop'][1]}",
            "first_failure": m.get("first_failure")}


def report(out: Path, seeds):
    rows = []
    for scenario, arch, cfg in PLAN:
        for seed in seeds:
            run = out / f"{cfg}_s{seed}"
            if run.exists():
                rows.append(row(scenario, arch, cfg, seed, run))
    if not rows:
        return ""
    keys = list(rows[0])
    lines = ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
    lines += ["| " + " | ".join("-" if r[k] is None else str(r[k]) for k in keys) + " |" for r in rows]
    text = "\n".join(lines) + "\n"
    (out / "report.md").write_text(text)
    (out / "report.json").write_text(json.dumps(rows, indent=1))
    return text


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="runs/dp_matrix")
    ap.add_argument("--seeds", type=int, nargs="*", default=[0, 1])
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--python", default=sys.executable)
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if not args.report:
        for seed in args.seeds:
            for scenario, arch, cfg in PLAN:
                if args.only and cfg not in args.only:
                    continue
                run = out / f"{cfg}_s{seed}"
                if (run / "metrics.json").exists():
                    continue
                if run.exists():
                    subprocess.run(["rm", "-rf", str(run)], check=True)
                cmd = [args.python, "-m", "autonomy.run", "--config", f"autonomy/configs/{cfg}.json", "--out", str(run),
                       "--seed", str(seed), "--launch-godot"]
                print(">>", " ".join(cmd), flush=True)
                try:
                    subprocess.run(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=420)
                except subprocess.TimeoutExpired:
                    print("timeout", run, flush=True)
                print(json.dumps(row(scenario, arch, cfg, seed, run)), flush=True)
    print(report(out, args.seeds))


if __name__ == "__main__":
    main()
