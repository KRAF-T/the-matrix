"""Paired comparison matrix for MATCH-COORDINATION-001: strategies x scenarios x seeds, through the real supervisor.

    .venv/bin/python -m examples.match_coordination.matrix --strategies ref_stack,coord_stack \
        --scenarios idle,mirror --seeds 11,12,13 --out runs/mc
    .venv/bin/python -m examples.match_coordination.matrix --report runs/mc      # tables only

Every case is one complete 100 s match: both main robots (``autonomy.program``), the yellow PAMIs, the yellow team
station and the beacon computers of both teams (``beacons.supervised``).  Beacon cameras need a rendering Godot, so
the simulator is windowed and a match takes ~2 min of wall time; cases run one after the other (fixed ports).  A case
whose ``summary.json`` exists is skipped, so an interrupted series can be resumed.  The seed drives the sensor
noise, the PAMI wheel-radius errors and the network emulation; the same seed is used for every strategy, so the
comparison is paired.

Strategies (program configuration + simulator assumptions) and scenarios are the two tables below.  Everything the
program sees is the public SDK and the beacon link: the harness reads the ground truth only after the match, for the
score (``autonomy.scoring``) and for the analysis.
"""
from __future__ import annotations

import argparse
import copy
import json
import statistics
import subprocess
import sys
import time
from pathlib import Path

from examples.distributed_perception.full_match import BEACONS, COMPACT_NODE, NOMINAL_NET, SATURATED_NET, jsonl

ROOT = Path(__file__).resolve().parents[2]
PY = str(ROOT / ".venv/bin/python") if (ROOT / ".venv/bin/python").exists() else sys.executable
BASE_SENSORS = "examples/configs/pami-yellow.json"

STACK_SIM = {"robot_max_speed_m_s": 1.2, "robot_max_turn_rad_s": 3.0,
             "dynamics_overrides": {"drivetrain": {"max_wheel_rad_s": 30.0}}}
STACK_GRIPPER = {"carry_stack": True, "stack_lift_m": 0.012, "stack_friction_mu": 0.4}
STACK_LOOP = {"bridge_physics_poll": True, "isolate_camera_draws": True, "dashboard_hz": 30}

# name: (program configuration, stack assumptions?)
STRATEGIES = {
    "ref_full": ("autonomy/configs/dp_base.json", False),
    "ref_stack": ("autonomy/configs/mc_ref_stack.json", True),
    "coord_full": ("autonomy/configs/mc_coord_full.json", False),
    "coord_stack": ("autonomy/configs/mc_coord_stack.json", True),
    # ablations of coord_stack (docs/match-coordination.md)
    "abl_time": ("autonomy/configs/mc_abl_time.json", True),
    "abl_time_pami": ("autonomy/configs/mc_abl_time_pami.json", True),
    "abl_dynamic": ("autonomy/configs/mc_abl_dynamic.json", True),
    "abl_lidar": ("autonomy/configs/mc_abl_lidar.json", True),       # reference + swept LiDAR zone only
}

# Yellow-world waypoints of the blocking opponent (the builder converts them to the blue team frame).
BLOCKER_WORLD = [{"t": 8.0, "x": 0.55, "y": 0.10, "yaw": 3.14159, "speed": 0.5},
                 {"t": 14.0, "x": 0.62, "y": 0.50, "yaw": 3.14159, "speed": 0.5}]

DISTURBED_YELLOW_NODES = {"publish_hz": 10, "outages": [{"start_s": 20.0, "end_s": 48.0}, {"start_s": 62.0, "end_s": 80.0}]}

# name: (opponent program, description)
SCENARIOS = {
    "idle": ("passive", "inactive opponent"),
    "mirror": ("same", "mirror match: the opponent plays the same program"),
    "blocker": ("blocker", "opponent parks on our quarry approach and the far PAMI corridor"),
    "net_saturated": ("passive", "16 kbit/s links, compact beacon protocol, 3 kB queue"),
    "net_interrupted": ("passive", "yellow beacon link down 40-100 s, PAMI radio down 60-100 s, intent link down"),
    "slip": ("passive", "traction 0.5 over the whole yellow half"),
    "manip_fail": ("passive", "first grasp attempt of the yellow gripper fails (jaws blocked)"),
    "beacon_loss": ("passive", "yellow beacon computers down 20-48 s and 62-80 s"),
}


def _world_to_blue(w):
    return {**w, "x": -w["x"], "y": -w["y"], "yaw": (w.get("yaw", 0.0) + 3.14159265) % 6.2831853 - 3.14159265}


def build(strategy, scenario, seed, out):
    program_cfg, stack = STRATEGIES[strategy]
    opponent, _ = SCENARIOS[scenario]
    config = json.loads((ROOT / BASE_SENSORS).read_text())
    sim = config["simulation"]
    sim["central_camera_owner"] = "per_team"
    sim["random_seed"] = seed
    sim["pami"]["random_seed"] = seed
    sim["pami"]["station_cameras"] = []
    radio = {}
    beacons = copy.deepcopy(BEACONS)
    beacons["out_dir"] = str(out / "beacons")
    beacons["network"] = {**beacons["network"], "seed": seed}
    intent_link = {}
    if stack:
        sim.update(copy.deepcopy(STACK_SIM))
        config["physical_provisional"].setdefault("gripper", {}).update(STACK_GRIPPER)
        sim["loop_timing"] = dict(STACK_LOOP)
    if scenario == "net_saturated":
        beacons["network"] = {**SATURATED_NET, "seed": seed}
        beacons["node"] = copy.deepcopy(COMPACT_NODE)
    elif scenario == "net_interrupted":
        beacons["teams_override"] = {"yellow": {"network": {**NOMINAL_NET, "seed": seed,
                                                            "outages": [{"start_s": 40.0, "end_s": 100.0}]}}}
        radio = {"outages": [[60.0, 100.0]]}
        intent_link = {"outages": [[40.0, 100.0]]}
    elif scenario == "slip":
        sim.setdefault("dynamics_overrides", {}).setdefault("drivetrain", {})["surface_zones"] = [
            {"bounds_xz": [-1.0, 0.0, -1.0, 1.0], "traction": 0.5}]
    elif scenario == "manip_fail":
        config["physical_provisional"].setdefault("gripper", {})["fault_grasp_attempts"] = {"yellow": [1]}
    elif scenario == "beacon_loss":
        beacons["teams_override"] = {"yellow": {"node": copy.deepcopy(DISTURBED_YELLOW_NODES)}}
    sim["pami"]["radio"] = {**sim["pami"].get("radio", {}), **radio}
    out.mkdir(parents=True, exist_ok=True)
    (out / "sensors.json").write_text(json.dumps(config, indent=1))

    def program(team, cfg_path):
        return [PY, "-m", "autonomy.program", "--config", cfg_path, "--log", str(out / f"{team}.jsonl"),
                "--metrics", str(out / f"{team}_metrics.json")]
    yellow_cfg = str(ROOT / program_cfg)
    if intent_link:       # the scenario shapes the robot -> station link: a derived configuration next to the logs
        derived = {"extends": yellow_cfg, "coordination": {"intent_link": intent_link}}
        yellow_cfg = str(out / "yellow_config.json")
        Path(yellow_cfg).write_text(json.dumps(derived, indent=1))
    yellow = program("yellow", yellow_cfg)
    if opponent == "same":
        blue = program("blue", yellow_cfg)
    elif opponent == "blocker":
        blocker = {"extends": str(ROOT / "autonomy/configs/mc_blocker.json"),
                   "blocker": {"waypoints": [_world_to_blue(w) for w in BLOCKER_WORLD]},
                   "simulator": {"overrides": {"simulation": {k: v for k, v in STACK_SIM.items()
                                                              if k.startswith("robot_max")} if stack else {}}}}
        (out / "blue_config.json").write_text(json.dumps(blocker, indent=1))
        blue = program("blue", str(out / "blue_config.json"))
    else:
        blue = [PY, "-m", "examples.match_coordination.passive_robot"]
    supervisor = {
        "mode": "dual", "yellow": yellow, "blue": blue, "sensor_config": str(out / "sensors.json"), "beacons": beacons,
        "pamis": {pid: [PY, "-m", "pami.main", "--log", str(out / f"{pid}.jsonl")] for pid in ("pami_1", "pami_2")},
        "station": [PY, "-m", "team_station.main", "--perception", "beacons", "--log", str(out / "station.jsonl")],
        "intent": True, "engine_args": ["--disable-vsync"],
        "headless": False, "final_score": True, "startup_timeout_wall_s": 90, "match_timeout_wall_s": 400}
    (out / "supervisor.json").write_text(json.dumps(supervisor, indent=1))
    return out / "supervisor.json"


def _load(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError):
        return None


def corridor_times(rows):
    """From the main robot's own estimate log: the corridors it occupies at 85 s and when it last left them (post hoc)."""
    from autonomy.coordination.corridors import PamiCorridors
    corridors = PamiCorridors()
    est = [r for r in rows if r.get("kind") == "estimate" and "match_t" in r]
    at85 = min(est, key=lambda r: abs(r["match_t"] - 85.0)) if est else None
    in_way_at_85 = sorted(corridors.blocked_by(at85["x"], at85["y"])) if at85 else None
    clear = {}
    for name in ("far", "near"):
        last = None
        for r in est:
            if corridors.distance(name, r["x"], r["y"]) < corridors.clear_radius_m:
                last = r["match_t"]
        clear[name] = last          # last time it was inside the band (None: never)
    return in_way_at_85, clear


def first_motion(rows):
    for r in rows:
        cmd = r.get("cmd")
        if cmd and any(abs(c) > 1e-6 for c in cmd):
            return round(r["t"], 2)
    return None


def timing(rows):
    """Execution-timing indicators of the main robot's loop: they differ from run to run with the same seed (the simulator
    runs in real time next to the controllers, so scheduling decides how many control iterations a second of match gets)."""
    loops = [r for r in rows if r.get("kind") == "loop"]
    if len(loops) < 10:
        return {}
    bridge = sorted(r["bridge_ms"] for r in loops if "bridge_ms" in r)
    span = loops[-1]["t"] - loops[0]["t"]
    return {"loop_hz": round(len(loops) / span, 2) if span > 0 else None,
            "bridge_ms_p50": round(bridge[len(bridge) // 2], 1) if bridge else None,
            "bridge_ms_p95": round(bridge[int(0.95 * len(bridge))], 1) if bridge else None,
            "wall_per_sim": round((loops[-1]["wall"] - loops[0]["wall"]) / span, 3) if span > 0 else None}


def summarise(strategy, scenario, seed, out):
    out = Path(out)
    text = (out / "supervisor.log").read_text(errors="replace") if (out / "supervisor.log").exists() else ""
    score = next((json.loads(l) for l in text.splitlines() if l.startswith('{"event": "score"')), None)
    detail = ((score or {}).get("detail") or {}).get("yellow", {})
    station = jsonl(out / "station.jsonl")
    decisions = [l for l in station if l.get("event") == "decision"]
    pamis = {}
    for pid in ("pami_1", "pami_2"):
        rows = jsonl(out / f"{pid}.jsonl")
        s = next((l for l in reversed(rows) if l.get("event") == "summary"), {})
        pamis[pid] = {k: s.get(k) for k in ("state", "path_id", "path_source")}
        pamis[pid]["first_motion_s"] = first_motion([r for r in rows if "cmd" in r])
    yellow = jsonl(out / "yellow.jsonl")
    in_way, clear = corridor_times(yellow)
    metrics = _load(out / "yellow_metrics.json") or {}
    blue_log = jsonl(out / "blue.jsonl")
    coord = next((r for r in yellow if r.get("kind") == "coordination"), {})
    return {"strategy": strategy, "scenario": scenario, "seed": seed,
            "yellow": (score or {}).get("yellow"), "blue": (score or {}).get("blue"),
            "arrival": detail.get("arrival"), "walls": detail.get("walls"), "stones": detail.get("stones_in_zones"),
            "pami_points": (detail.get("pami") or {}).get("points"),
            "pami_douves": (detail.get("pami") or {}).get("douves"),
            "pamis": pamis, "decisions": len(decisions),
            "own_in_corridor_at_85": in_way, "corridor_last_inside_s": clear,
            "obstacle_holds": sum(1 for r in yellow if r.get("kind") == "hold_start" and r.get("type") == "obstacle"),
            "stuck_events": sum(1 for r in yellow if r.get("kind") == "stuck"),
            "aborts": sum(1 for r in yellow if r.get("kind") == "abort"),
            "failures": sum(1 for r in yellow if r.get("kind") == "failure"),
            "collision_ticks_yellow": ((score or {}).get("collision_ticks") or {}).get("yellow"),
            "timing": timing(yellow), "pami_team": (coord.get("features") or {}).get("pami_team"),
            "intent_link_yellow": coord.get("intent_link"),
            "intent_link_blue": next((r.get("intent_link") for r in blue_log if r.get("kind") == "coordination"), None),
            "strategy_result": {k: metrics.get(k) for k in ("strategy",) if k in metrics}}


def run_case(strategy, scenario, seed, root, force=False):
    out = Path(root) / f"{strategy}__{scenario}__s{seed}"
    if (out / "summary.json").exists() and not force:
        return json.loads((out / "summary.json").read_text())
    for stale in list(out.glob("*.jsonl")) + list(out.glob("*_metrics.json")) if out.exists() else []:
        stale.unlink()
    supervisor = build(strategy, scenario, seed, out)
    started = time.monotonic()
    with open(out / "supervisor.log", "w") as log:
        code = subprocess.run([PY, "match_supervisor.py", str(supervisor)], cwd=ROOT, stdout=log,
                              stderr=subprocess.STDOUT).returncode
    result = summarise(strategy, scenario, seed, out)
    result.update(exit_code=code, wall_s=round(time.monotonic() - started, 1))
    (out / "summary.json").write_text(json.dumps(result, indent=1))
    print(f"{strategy} {scenario} s{seed}: exit {code} yellow {result['yellow']} blue {result['blue']} "
          f"PAMI {result['pami_points']} arrival {result['arrival']} ({result['wall_s']} s)", flush=True)
    return result


def _iqr(values):
    v = sorted(values)
    if len(v) < 2:
        return 0.0
    q = statistics.quantiles(v, n=4, method="inclusive")
    return q[2] - q[0]


def paired(rows, reference, candidate, scenario, resamples=4000):
    """Per-seed paired difference candidate - reference: mean, median, wins/ties/losses and a bootstrap 95 % interval of
    the mean difference (fixed resampling seed: the report is reproducible)."""
    import random
    ref = {r["seed"]: r["yellow"] or 0 for r in rows if r["scenario"] == scenario and r["strategy"] == reference}
    cand = {r["seed"]: r["yellow"] or 0 for r in rows if r["scenario"] == scenario and r["strategy"] == candidate}
    diffs = [cand[s] - ref[s] for s in sorted(ref.keys() & cand.keys())]
    if not diffs:
        return None
    rng = random.Random(0)
    means = sorted(statistics.mean(rng.choices(diffs, k=len(diffs))) for _ in range(resamples))
    return {"n": len(diffs), "mean": statistics.mean(diffs), "median": statistics.median(diffs),
            "wins": sum(d > 0 for d in diffs), "ties": sum(d == 0 for d in diffs), "losses": sum(d < 0 for d in diffs),
            "ci95": (means[int(0.025 * resamples)], means[int(0.975 * resamples) - 1])}


def report(root, reference="ref_stack"):
    root = Path(root)
    rows = [json.loads(p.read_text()) for p in sorted(root.glob("*/summary.json"))]
    groups = {}
    for r in rows:
        groups.setdefault((r["scenario"], r["strategy"]), []).append(r)
    lines = ["| Scenario | Strategy | n | Score median | mean | IQR | min / max | Full returns | PAMI median | PAMI = 10 | Wall (s) |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for (scenario, strategy), rs in sorted(groups.items()):
        scores = [r["yellow"] or 0 for r in rs]
        pamis = [r["pami_points"] or 0 for r in rs]
        lines.append(f"| {scenario} | {strategy} | {len(rs)} | {statistics.median(scores):g} | {statistics.mean(scores):.1f} | "
                     f"{_iqr(scores):g} | {min(scores)} / {max(scores)} | "
                     f"{sum(1 for r in rs if r['arrival'] == 10)}/{len(rs)} | {statistics.median(pamis):g} | "
                     f"{sum(1 for p in pamis if p >= 10)}/{len(rs)} | {round(statistics.mean(r['wall_s'] for r in rs))} |")
    pair_lines = []
    for scenario in sorted({k[0] for k in groups}):
        for strategy in sorted({k[1] for k in groups if k[0] == scenario} - {reference}):
            p = paired(rows, reference, strategy, scenario)
            if p:
                pair_lines.append(f"| {scenario} | {strategy} vs {reference} | {p['n']} | {p['mean']:+.1f} | {p['median']:+g} | "
                                  f"{p['wins']} / {p['ties']} / {p['losses']} | [{p['ci95'][0]:+.1f}, {p['ci95'][1]:+.1f}] |")
    text = "\n".join(lines) + "\n"
    if pair_lines:
        text += ("\nPaired by seed (candidate - reference, score of the main robot):\n\n"
                 "| Scenario | Comparison | n pairs | Mean diff | Median diff | Wins / ties / losses | Bootstrap 95 % CI of the mean |\n"
                 "|---|---|---|---|---|---|---|\n" + "\n".join(pair_lines) + "\n")
    (root / "report.md").write_text(text)
    (root / "report.json").write_text(json.dumps(rows, indent=1))
    print(text)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--strategies", default="ref_stack")
    ap.add_argument("--scenarios", default="idle")
    ap.add_argument("--seeds", default="11")
    ap.add_argument("--out", default="runs/mc")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--report", default=None, help="only rebuild the tables of an existing series")
    args = ap.parse_args(argv)
    if args.report:
        report(ROOT / args.report)
        return
    root = ROOT / args.out
    for seed in (int(s) for s in args.seeds.split(",")):
        for scenario in args.scenarios.split(","):
            for strategy in args.strategies.split(","):       # paired: same seed and scenario, back to back
                run_case(strategy, scenario, seed, root, args.force)
    report(root)


if __name__ == "__main__":
    main()
