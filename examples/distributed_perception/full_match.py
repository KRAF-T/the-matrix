"""Two-team matches with PAMI, distributed perception and network disturbances, through the real supervisor.

    python -m examples.distributed_perception.full_match [--cases nominal,disturbed,...] [--out runs/dp-full]
    python -m examples.distributed_perception.full_match --report runs/dp-full

Every case is one complete match (``match_supervisor.py``, mode dual): both reference robot programs
(``autonomy.program``, strategy ``dp_base.json``), the yellow PAMIs and team station, and the beacon computers of
**both** teams (``beacons.supervised``).  The beacon cameras (central per team + lateral, 1920x1080, 10 Hz) are
withheld from the robots: their pose fixes come only from the beacons.  Godot runs windowed: a headless
simulator renders no camera image.  The station receives the beacon
observations and coverage, no video (``station_cameras`` empty).

Cases (network figures are scenario assumptions, not measurements of a venue):

* ``nominal``: 4 +/- 2 ms, 0.5 % loss, 2 Mbit/s;
* ``disturbed``: yellow link 40 +/- 25 ms, 3 % loss + bursts, 256 kbit/s with 128 kbit/s of background traffic,
  a 4 s outage at 30 s, the yellow central beacon reboots at 45 s (3 s down), the lateral image is masked 60-66 s;
  blue 2 % loss; PAMI radio 10 % loss; JSON batches at 10 Hz;
* ``disturbed_compact``: the same disturbances with the compact, prioritised, adaptive protocol below;
* ``saturated_json``: 16 kbit/s left on both links (48 kbit/s, 32 of background), 3 kB queue, JSON batches at a
  fixed 10 Hz (the protocol before this work);
* ``saturated_compact``: same link, compact binary batches, latest observation per object, priority order,
  coverage at most every second, adaptive rate (AIMD on the robot's reports).

The per-case summary gives the score of both teams, the PAMI result and which decision it acted on, per team the
beacon traffic (batches, bytes, coalesced/dropped observations, reboots seen), the robot's reception (accepted,
gaps, restarts, delay) and fusion (accepted fixes, age), and the station's view (batches, fresh coverage, path
status at the decision).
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
BASE_SENSORS = "examples/configs/pami-yellow.json"
PROGRAM_CONFIG = "autonomy/configs/dp_base.json"

NOMINAL_NET = {"latency_ms": 4.0, "jitter_ms": 2.0, "loss": 0.005, "bandwidth_kbps": 2000, "queue_limit_bytes": 65536,
               "seed": 1}
SATURATED_NET = {"latency_ms": 30.0, "jitter_ms": 15.0, "loss": 0.02, "bandwidth_kbps": 48, "background_kbps": 32,
                 "queue_limit_bytes": 3000, "seed": 3}
BEACONS = {"cameras": {"central": {"hz": 10, "resolution_px": [1920, 1080]},
                       "lateral": {"hz": 10, "resolution_px": [1920, 1080]}},
           "robot_method": "plane", "node": {"publish_hz": 10}, "network": NOMINAL_NET}
COMPACT_NODE = {"publish_hz": 10, "compact": True, "coalesce": True, "max_batch_bytes": 400, "coverage_every_s": 1.0,
                "adaptive": {"enabled": True, "min_hz": 2, "max_hz": 10, "step_hz": 1, "max_loss": 0.05,
                             "max_rtt_ms": 300, "report_timeout_s": 1.5}}

DISTURBED_YELLOW = {
    "network": {"latency_ms": 40.0, "jitter_ms": 25.0, "loss": 0.03,
                "burst": {"p_enter": 0.02, "p_exit": 0.3, "loss_in_burst": 1.0},
                "bandwidth_kbps": 256, "background_kbps": 128, "queue_limit_bytes": 16000,
                "outages": [{"start_s": 30.0, "end_s": 34.0}], "seed": 2},
    "nodes": {"central": {"reboots": [{"at_s": 45.0, "down_s": 3.0}]},
              "lateral": {"occlusions": [{"start_s": 60.0, "end_s": 66.0, "region": [0.3, 0.2, 0.8, 0.9]}]}}}
DISTURBED_BLUE = {"network": {**NOMINAL_NET, "loss": 0.02, "seed": 5}}

# name: (beacons overrides, PAMI radio overrides)
CASES = {
    "nominal": ({}, {}),
    "disturbed": ({"teams_override": {"yellow": DISTURBED_YELLOW, "blue": DISTURBED_BLUE}}, {"loss_probability": 0.10}),
    "disturbed_compact": ({"node": COMPACT_NODE, "teams_override": {"yellow": DISTURBED_YELLOW, "blue": DISTURBED_BLUE}},
                          {"loss_probability": 0.10}),
    "saturated_json": ({"network": SATURATED_NET, "node": {"publish_hz": 10}}, {}),
    "saturated_compact": ({"network": SATURATED_NET, "node": COMPACT_NODE}, {}),
}


def build(case, out):
    beacons_over, radio = CASES[case]
    config = json.loads((ROOT / BASE_SENSORS).read_text())
    sim = config["simulation"]
    sim["central_camera_owner"] = "per_team"
    sim["pami"]["station_cameras"] = []               # the station gets beacon observations, no video
    sim["pami"]["radio"] = {**sim["pami"].get("radio", {}), **radio}
    out.mkdir(parents=True, exist_ok=True)
    (out / "sensors.json").write_text(json.dumps(config, indent=1))
    beacons = {**copy.deepcopy(BEACONS), **copy.deepcopy(beacons_over), "out_dir": str(out / "beacons")}

    def program(team):
        return [PY, "-m", "autonomy.program", "--config", PROGRAM_CONFIG, "--log", str(out / f"{team}.jsonl"),
                "--metrics", str(out / f"{team}_metrics.json")]
    supervisor = {
        "mode": "dual", "yellow": program("yellow"), "blue": program("blue"),
        "sensor_config": str(out / "sensors.json"), "beacons": beacons,
        "pamis": {pid: [PY, "-m", "pami.main", "--log", str(out / f"{pid}.jsonl")] for pid in ("pami_1", "pami_2")},
        "station": [PY, "-m", "team_station.main", "--perception", "beacons", "--log", str(out / "station.jsonl")],
        "headless": False, "final_score": True, "startup_timeout_wall_s": 90, "match_timeout_wall_s": 400}
    (out / "supervisor.json").write_text(json.dumps(supervisor, indent=1))
    return out / "supervisor.json"


def jsonl(path):
    out = []
    if path.exists():
        for line in path.read_text().splitlines():
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


def _load(path):
    try:
        return json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return None


def summarise(case, out):
    text = (out / "supervisor.log").read_text(errors="replace") if (out / "supervisor.log").exists() else ""
    lines = text.splitlines()
    score = next((json.loads(l) for l in lines if l.startswith('{"event": "score"')), None)
    radio = next((json.loads(l.split("PAMI radio : ", 1)[1]) for l in lines if "PAMI radio : " in l), None)
    teams = {}
    for team in ("yellow", "blue"):
        metrics = _load(out / f"{team}_metrics.json") or {}
        rx = metrics.get("beacon_receiver") or {}
        fusion = metrics.get("beacon") or {}
        deploy = _load(out / "beacons" / team / "summary.json") or {}
        nodes = {name: {k: (n or {}).get(k) for k in ("batches", "bytes_sent", "observations", "coalesced",
                                                     "dropped_budget", "reboots", "down_skipped", "processed")}
                 | {"adaptive_hz": ((n or {}).get("adaptive") or {}).get("final_hz"),
                    "processing_ms_p50": ((n or {}).get("processing_ms") or {}).get("p50")}
                 for name, n in (deploy.get("nodes") or {}).items()}
        net = deploy.get("network") or {}
        teams[team] = {
            "score": (score or {}).get(team), "nodes": nodes,
            "network": {k: net.get(k) for k in ("received", "forwarded", "dropped_loss", "dropped_burst", "dropped_outage",
                                                "dropped_queue")} | {"delay_ms": net.get("delay_ms")},
            "robot_receiver": {"accepted": (rx.get("counts") or {}).get("accepted"), "kbps": rx.get("kbps"),
                               "gaps": rx.get("sequence_gaps"), "restarts": rx.get("restarts"),
                               "stale_boot": (rx.get("counts") or {}).get("stale_boot"),
                               "rejected": {k: v for k, v in (rx.get("counts") or {}).items() if k.startswith("rejected")},
                               "net_delay_ms": rx.get("net_delay_ms")},
            "fusion": {"counts": fusion.get("counts"), "own_age_s": fusion.get("own_age_s"),
                       "relocalizations": fusion.get("relocalizations")},
            "final_state": (metrics.get("strategy") or {}).get("state") if isinstance(metrics.get("strategy"), dict) else None}
    station = jsonl(out / "station.jsonl")
    decisions = [l for l in station if l.get("event") == "decision"]
    summary = next((l for l in reversed(station) if l.get("event") == "summary"), {})
    pamis = {}
    for pid in ("pami_1", "pami_2"):
        s = next((l for l in reversed(jsonl(out / f"{pid}.jsonl")) if l.get("event") == "summary"), {})
        pamis[pid] = {k: s.get(k) for k in ("state", "path_id", "path_source")}
    pami_score = ((score or {}).get("detail") or {}).get("yellow", {}).get("pami") if score else None
    sources = ((summary.get("world") or {}).get("sources") or [{}])
    return {"case": case, "score": {k: (score or {}).get(k) for k in ("yellow", "blue")},
            "pami_points": (pami_score or {}).get("points"), "pamis": pamis, "pami_radio": radio,
            "station": {"perception": sources[0], "decisions": len(decisions),
                        "last_status": decisions[-1].get("status") if decisions else None,
                        "last_assignment": decisions[-1].get("assignment") if decisions else None},
            "teams": teams}


def report(root):
    rows = [json.loads(p.read_text()) for p in sorted(root.glob("*/summary.json"))]
    lines = ["| Case | Score Y / B | PAMI pts | PAMI 1 / 2 | Team | Batches sent / recv | kbit/s recv | Gaps | Restarts | Own fixes | Fix age p95 (s) |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        for k, team in enumerate(("yellow", "blue")):
            t = r["teams"][team]
            sent = sum((n.get("batches") or 0) for n in t["nodes"].values())
            fusion = t["fusion"]["counts"] or {}
            head = (f'| {r["case"]} | {r["score"]["yellow"]} / {r["score"]["blue"]} | {r["pami_points"]} | '
                    f'{r["pamis"]["pami_1"]["path_id"] or "-"} ({r["pamis"]["pami_1"]["path_source"] or "-"}) / '
                    f'{r["pamis"]["pami_2"]["path_id"] or "-"} ({r["pamis"]["pami_2"]["path_source"] or "-"}) ') if k == 0 else "| | | | "
            gaps = sum((t["robot_receiver"]["gaps"] or {}).values())
            restarts = sum((t["robot_receiver"]["restarts"] or {}).values())
            lines.append(f'{head}| {team} | {sent} / {t["robot_receiver"]["accepted"]} | {t["robot_receiver"]["kbps"]} | '
                         f'{gaps} | {restarts} | {fusion.get("own_accepted", 0)} | {(t["fusion"]["own_age_s"] or {}).get("p95")} |')
    (root / "report.md").write_text("\n".join(lines) + "\n")
    (root / "report.json").write_text(json.dumps(rows, indent=1))
    print("\n".join(lines))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cases", default=",".join(CASES))
    parser.add_argument("--out", default="runs/dp-full")
    parser.add_argument("--report", default=None, help="only rebuild report.md from an existing series")
    args = parser.parse_args(argv)
    if args.report:
        report(ROOT / args.report)
        return
    root = ROOT / args.out
    for case in args.cases.split(","):
        out = root / case
        for stale in list(out.glob("*.jsonl")) + list(out.glob("*_metrics.json")):
            stale.unlink()
        supervisor = build(case, out)
        started = time.monotonic()
        with open(out / "supervisor.log", "w") as log:
            code = subprocess.run([PY, "match_supervisor.py", str(supervisor)], cwd=ROOT, stdout=log,
                                  stderr=subprocess.STDOUT).returncode
        result = summarise(case, out)
        result.update(exit_code=code, wall_s=round(time.monotonic() - started, 1))
        (out / "summary.json").write_text(json.dumps(result, indent=1))
        print(f"{case}: exit {code}, score {result['score']}, PAMI {result['pami_points']}, {result['wall_s']} s", flush=True)
    report(root)


if __name__ == "__main__":
    main()
