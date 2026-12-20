"""PAMI match series: nominal and stress cases through the real supervisor (Godot + PAMI + station processes).

    .venv/bin/python -m examples.pami_match.series [--cases nominal,radio_stress,...] [--out runs/pami-series]
    .venv/bin/python -m examples.pami_match.series --report runs/pami-series      # rebuild the table only

Each case overlays the base sensor configuration (``examples/configs/pami-yellow.json``), writes it next to the
logs, runs ``match_supervisor.py`` and summarises: PAMI points, where each PAMI ended, which decision it acted on
(station or on-board fallback), assignment and radio counters.  Cases run one after the other (fixed ports).
"""
from __future__ import annotations

import argparse
import copy
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PY = str(ROOT / ".venv/bin/python") if (ROOT / ".venv/bin/python").exists() else sys.executable
BASE = "examples/configs/pami-yellow.json"
STRESS = "examples/configs/pami-yellow-stress.json"
HARDWARE = {"yellow": {"front_range": {"position_m": [0, 0.055, -0.15]}, "front_tof": {"position_m": [0, 0.055, -0.15]}},
            "blue": {"front_range": {"position_m": [0, 0.055, -0.15]}, "front_tof": {"position_m": [0, 0.055, -0.15]}}}

# name: (base config, seed, radio overrides, pami args, station args, extra supervisor settings, extra simulation)
CASES = {
    "nominal": (BASE, 11, {}, [], ["--perception", "none"], {}, {}),
    "wheel_stress_s11": (STRESS, 11, {}, [], ["--perception", "none"], {}, {}),
    "wheel_stress_s12": (STRESS, 12, {}, [], ["--perception", "none"], {}, {}),
    "wheel_stress_s13": (STRESS, 13, {}, [], ["--perception", "none"], {}, {}),
    "radio_stress_s11": (BASE, 11, {"loss_probability": 0.3, "duplicate_probability": 0.3, "jitter_s": 0.3}, [],
                         ["--perception", "none"], {}, {}),
    "radio_stress_s12": (BASE, 12, {"loss_probability": 0.3, "duplicate_probability": 0.3, "jitter_s": 0.3}, [],
                         ["--perception", "none"], {}, {}),
    "radio_outage": (BASE, 11, {"outages": [[0.0, 100.0]]}, [], ["--perception", "none"], {}, {}),
    "no_return_blocks": (BASE, 11, {}, ["--no-return-blocks"], ["--perception", "none"], {}, {}),
    "avoid_unknown": (BASE, 11, {}, [], ["--perception", "none", "--unknown-policy", "avoid"], {}, {}),
    "hardware_lab": (BASE, 11, {}, [], ["--perception", "none"],
                     {"godot_args": ["--experimental-range-sensors", "--experimental-stack-gripper"],
                      "yellow": ["python3", "-m", "examples.pami_match.hardware_probe_robot"]},
                     {"experimental_hardware": HARDWARE}),
    "cameras": (BASE, 11, {}, [], ["--perception", "cameras"], {"headless": False}, {}),
}


def build(case, out):
    base, seed, radio, pami_args, station_args, supervisor_extra, simulation_extra = CASES[case]
    config = json.loads((ROOT / base).read_text())
    sim = config["simulation"]
    sim["random_seed"] = seed
    sim["pami"]["random_seed"] = seed
    sim["pami"]["radio"] = {**sim["pami"].get("radio", {}), **copy.deepcopy(radio)}
    sim.update(copy.deepcopy(simulation_extra))
    out.mkdir(parents=True, exist_ok=True)
    (out / "sensors.json").write_text(json.dumps(config, indent=1))
    supervisor = {
        "mode": "idle", "yellow": ["python3", "-m", "examples.pami_match.idle_robot"],
        "sensor_config": str(out / "sensors.json"),
        "pamis": {pid: [PY, "-m", "pami.main", "--log", str(out / f"{pid}.jsonl"), *pami_args]
                  for pid in ("pami_1", "pami_2")},
        "station": [PY, "-m", "team_station.main", "--log", str(out / "station.jsonl"), *station_args],
        "headless": True, "final_score": True, "startup_timeout_wall_s": 60, "match_timeout_wall_s": 300,
        **supervisor_extra}
    (out / "supervisor.json").write_text(json.dumps(supervisor, indent=1))
    return out / "supervisor.json"


def jsonl(path):
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def summarise(case, out):
    text = (out / "supervisor.log").read_text(errors="replace") if (out / "supervisor.log").exists() else ""
    score = next((json.loads(l) for l in text.splitlines() if l.startswith('{"event": "score"')), None)
    radio = next((json.loads(l.split("PAMI radio : ", 1)[1]) for l in text.splitlines() if "PAMI radio : " in l), None)
    pamis = {}
    for pid in ("pami_1", "pami_2"):
        lines = jsonl(out / f"{pid}.jsonl")
        summary = next((l for l in reversed(lines) if l.get("event") == "summary"), {})
        events = [l for l in lines if "event" in l and l.get("event") != "summary"]
        pamis[pid] = {"state": summary.get("state"), "path_id": summary.get("path_id"),
                      "path_source": summary.get("path_source"), "assignment": summary.get("assignment"),
                      "events": [f'{e["t"]:.2f} {e["event"]} {e.get("detail", "")}'.strip() for e in events
                                 if e["event"] not in ("radio_error",)][:20]}
    station = jsonl(out / "station.jsonl")
    station_summary = next((l for l in reversed(station) if l.get("event") == "summary"), {})
    decisions = [l for l in station if l.get("event") == "decision"]
    unconfirmed = [l for l in station if l.get("event") == "unconfirmed"]
    probe = next((json.loads(l) for l in text.splitlines() if l.startswith('{"event": "hardware_probe"')), None)
    pami_score = (score or {}).get("detail", {}).get("yellow", {}).get("pami") if score else None
    first = decisions[0] if decisions else {}
    return {"case": case, "pami_points": None if pami_score is None else pami_score.get("points"),
            "douves": None if pami_score is None else pami_score.get("douves"),
            "yellow_total": (score or {}).get("yellow"), "pamis": pamis, "radio": radio,
            "decisions": len(decisions), "status": first.get("status"), "unknown": first.get("unknown"),
            "world": station_summary.get("world"),
            "assignments": station_summary.get("assignments"), "hardware_probe": probe, "unconfirmed": unconfirmed[0]["pamis"] if unconfirmed else []}


def report(root):
    rows = [json.loads(p.read_text()) for p in sorted(root.glob("*/summary.json"))]
    lines = ["| Case | PAMI pts | PAMI 1 | PAMI 2 | Assign sends/resends/acks/dup acks | Radio sent/lost/dup/outage | Unconfirmed |",
             "|---|---|---|---|---|---|---|"]
    for r in rows:
        def pami(p):
            return f'{p["state"]} {p["path_id"] or "-"} ({p["path_source"] or "-"})'
        counts = (r.get("assignments") or {}).get("counts", {})
        radio = r.get("radio") or {}
        lines.append(f'| {r["case"]} | {r["pami_points"]} | {pami(r["pamis"]["pami_1"])} | {pami(r["pamis"]["pami_2"])} | '
                     f'{counts.get("sends", 0)}/{counts.get("resends", 0)}/{counts.get("acks", 0)}/{counts.get("duplicate_acks", 0)} | '
                     f'{radio.get("sent", "-")}/{radio.get("lost", "-")}/{radio.get("duplicated", "-")}/{radio.get("outage_dropped", "-")} | '
                     f'{", ".join(r["unconfirmed"]) or "-"} |')
    (root / "report.md").write_text("\n".join(lines) + "\n")
    (root / "report.json").write_text(json.dumps(rows, indent=1))
    print("\n".join(lines))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cases", default=",".join(c for c in CASES if c != "cameras"))
    parser.add_argument("--out", default="runs/pami-series")
    parser.add_argument("--report", default=None, help="only rebuild report.md from an existing series")
    args = parser.parse_args(argv)
    if args.report:
        report(ROOT / args.report)
        return
    root = ROOT / args.out
    for case in args.cases.split(","):
        out = root / case
        for stale in out.glob("*.jsonl"):
            stale.unlink()
        supervisor = build(case, out)
        started = time.monotonic()
        with open(out / "supervisor.log", "w") as log:
            code = subprocess.run([PY, "match_supervisor.py", str(supervisor)], cwd=ROOT, stdout=log,
                                  stderr=subprocess.STDOUT).returncode
        result = summarise(case, out)
        result.update(exit_code=code, wall_s=round(time.monotonic() - started, 1))
        (out / "summary.json").write_text(json.dumps(result, indent=1))
        print(f"{case}: exit {code}, {result['pami_points']} PAMI points, {result['wall_s']} s", flush=True)
    report(root)


if __name__ == "__main__":
    main()
