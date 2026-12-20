"""Evaluation-only tooling: ground-truth probe and offline metrics.

THIS MODULE MUST NEVER BE IMPORTED BY RUNTIME CONTROLLER MODULES (enforced by
``tests/python/test_autonomy_audit.py``).  The probe runs on its own thread with
the raw connection and writes ``evaluation/ground_truth.jsonl``; nothing flows
back to the controller.  Metrics are computed after the run from files.
"""
from __future__ import annotations

import bisect
import json
import math
import threading
import time
from pathlib import Path

from .field import (YELLOW_CONSTRUCTION_ZONES, YELLOW_THRONE_ROOM, godot_to_world_xy, robot_footprint,
                    stone_footprint)
from .geometry import Pose2D, wrap


class GroundTruthProbe:
    def __init__(self, connection, path: Path, period_s=0.05):
        self.connection = connection
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.period_s = period_s
        self._stop = threading.Event()
        self.samples = 0
        self.errors = 0
        self.thread = threading.Thread(target=self._run, daemon=True, name="ground-truth-probe")

    def start(self):
        self.thread.start()

    def snapshot(self):
        return self.connection.request("evaluation")["evaluation"]

    def _run(self):
        with open(self.path, "w", encoding="utf-8") as f:
            while not self._stop.is_set():
                try:
                    ev = self.snapshot()
                    f.write(json.dumps(world_truth(ev), separators=(",", ":")) + "\n")
                    self.samples += 1
                except Exception:
                    self.errors += 1
                self._stop.wait(self.period_s)

    def close(self):
        self._stop.set()
        self.thread.join(timeout=2.0)


def world_truth(ev):
    """Convert the simulator evaluation dictionary (Godot axes) to world frame."""
    rx, ry = godot_to_world_xy(ev["robot_position_godot_m"][0], ev["robot_position_godot_m"][2])
    ox, oy = godot_to_world_xy(ev["opponent_position_godot_m"][0], ev["opponent_position_godot_m"][2])
    stones = []
    for s in ev["stones"]:
        x, y = godot_to_world_xy(s["position_godot_m"][0], s["position_godot_m"][2])
        # Stone long axis = Godot local +X rotated by the body yaw (ignoring tilt).
        yaw_g = s["rotation_godot_rad"][1]
        lx, lz = math.cos(yaw_g), -math.sin(yaw_g)
        stones.append({"x": x, "y": y, "z": s["position_godot_m"][1], "long_axis_yaw": math.atan2(-lx, -lz),
                       "tilt": [s["rotation_godot_rad"][0], s["rotation_godot_rad"][2]]})
    return {"t": ev["time_s"], "robot": [rx, ry, ev["robot_rotation_godot_rad"][1]],
            "opponent": [ox, oy, ev["opponent_rotation_godot_rad"][1]], "stones": stones,
            "collision_stalled": ev.get("collision_stalled"), "collision_ticks": ev.get("collision_ticks"),
            "events": ev.get("events", [])[-5:]}


# ---------------------------------------------------------------------------- metrics

def load_jsonl(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def _truth_at(truth, t):
    times = [r["t"] for r in truth]
    i = bisect.bisect_left(times, t)
    if i >= len(truth):
        return truth[-1]
    if i > 0 and abs(times[i - 1] - t) < abs(times[i] - t):
        return truth[i - 1]
    return truth[i]


def _robot_truth_interp(truth, t):
    """Linearly interpolated true robot pose at simulation time t (None if outside)."""
    times = [r["t"] for r in truth]
    i = bisect.bisect_left(times, t)
    if i == 0 or i >= len(truth):
        return None
    a, b = truth[i - 1], truth[i]
    if b["t"] - a["t"] > 0.2 or b["t"] == a["t"]:
        return None
    w = (t - a["t"]) / (b["t"] - a["t"])
    ra, rb = a["robot"], b["robot"]
    return [ra[0] + w * (rb[0] - ra[0]), ra[1] + w * (rb[1] - ra[1]), ra[2] + w * wrap(rb[2] - ra[2])]


def compute_metrics(run_dir: Path):
    run_dir = Path(run_dir)
    log = load_jsonl(run_dir / "controller.jsonl")
    truth_path = run_dir / "evaluation" / "ground_truth.jsonl"
    truth = load_jsonl(truth_path) if truth_path.exists() else []
    summary = json.loads((run_dir / "summary.json").read_text()) if (run_dir / "summary.json").exists() else {}
    m = {"run": run_dir.name, "ground_truth_samples": len(truth)}
    est = [r for r in log if r["kind"] == "estimate"]
    if truth and est:
        errs, herrs, within2, worst = [], [], 0, None
        for r in est:
            g = _robot_truth_interp(truth, r["t"])
            if g is None:
                continue
            e = math.hypot(r["x"] - g[0], r["y"] - g[1])
            errs.append(e)
            herrs.append(abs(wrap(r["yaw"] - g[2])))
            within2 += int(e <= 2 * r["sigma_xy"])
            if worst is None or e > worst[0]:
                worst = (e, r["t"], r.get("state"))
        if errs:
            m["position_error_m"] = {"mean": sum(errs) / len(errs), "max": max(errs), "final": errs[-1],
                                     "max_at": {"t": worst[1], "state": worst[2]}}
            m["heading_error_rad"] = {"mean": sum(herrs) / len(herrs), "max": max(herrs), "final": herrs[-1]}
            m["uncertainty_consistency"] = {"fraction_error_within_2sigma": within2 / len(errs),
                                            "final_sigma_xy": est[-1]["sigma_xy"]}
    # Stone pose estimation error: target estimate vs nearest true stone at that time.
    targets = [r for r in log if r["kind"] == "target"]
    if truth and targets:
        r = targets[0]
        g = _truth_at(truth, r["t"])
        best = min(g["stones"], key=lambda s: math.hypot(s["x"] - r["center"][0], s["y"] - r["center"][1]) + abs(s["z"] - r["center"][2]))
        m["stone_estimate_error_m"] = math.dist(r["center"], [best["x"], best["y"], best["z"]])
        m["stone_estimate_error_xy_m"] = math.hypot(r["center"][0] - best["x"], r["center"][1] - best["y"])
    # Alignment error before grasp: true stone in true robot frame at the grasp transition.
    grasp_t = next((r["t"] for r in log if r["kind"] == "transition" and r["state"] == "GRASP"), None)
    if truth and grasp_t is not None:
        g = _truth_at(truth, grasp_t)
        robot = Pose2D(*g["robot"])
        nearest = min(g["stones"], key=lambda s: math.hypot(s["x"] - robot.compose(0.25, 0)[0], s["y"] - robot.compose(0.25, 0)[1]) + abs(s["z"] - 0.275))
        lx, ly = robot.to_local(nearest["x"], nearest["y"])
        m["alignment_before_grasp"] = {"forward_m": lx, "lateral_m": ly, "forward_error_m": lx - 0.25,
                                       "yaw_error_rad": wrap(2 * (nearest["long_axis_yaw"] - robot.yaw - math.pi / 2)) / 2,
                                       "stone_z_m": nearest["z"]}
    # Placement: follow *our* stone (the one in front of the gripper at the grasp
    # transition) to the end of the match; other moved stones are reported separately.
    if truth:
        start, end = truth[0], truth[-1]
        ours = None
        if grasp_t is not None:
            g = _truth_at(truth, grasp_t)
            robot = Pose2D(*g["robot"])
            gx, gy = robot.compose(0.25, 0.0)
            ours = min(range(len(g["stones"])), key=lambda i: math.hypot(g["stones"][i]["x"] - gx, g["stones"][i]["y"] - gy)
                       + abs(g["stones"][i]["z"] - 0.275))
        moved = []
        for i, (s0, s1) in enumerate(zip(start["stones"], end["stones"])):
            if math.hypot(s1["x"] - s0["x"], s1["y"] - s0["y"]) < 0.05 and abs(s1["z"] - s0["z"]) < 0.05:
                continue
            fp = stone_footprint(s1["x"], s1["y"], s1["long_axis_yaw"])
            moved.append({"index": i, "ours": i == ours, "x": s1["x"], "y": s1["y"], "z": s1["z"],
                          "long_axis_yaw": s1["long_axis_yaw"], "tilt": s1["tilt"],
                          "zones": [z.name for z in YELLOW_CONSTRUCTION_ZONES if z.overlaps(fp)],
                          "fully_in": [z.name for z in YELLOW_CONSTRUCTION_ZONES if z.contains(fp)]})
        m["moved_stones"] = moved
        mine = next((p for p in moved if p["ours"]), None)
        m["our_stone"] = mine
        # Geometric placement only (no official scoring): resting on the table (z ~ 0.055),
        # vertical projection overlapping a yellow construction zone.
        m["placement_success"] = bool(mine and mine["zones"] and abs(mine["z"] - 0.055) < 0.02)
        m["placement_fully_inside"] = bool(mine and mine["fully_in"])
        if mine and placements_estimate(log):
            pe = placements_estimate(log)
            m["placement_estimate_error_m"] = math.hypot(pe["x"] - mine["x"], pe["y"] - mine["y"])
        rf = robot_footprint(Pose2D(*end["robot"]))
        m["arrival"] = {"fully_inside": YELLOW_THRONE_ROOM.contains(rf), "partially_inside": YELLOW_THRONE_ROOM.overlaps(rf),
                        "final_pose": end["robot"], "time_s": end["t"]}
        stalls = 0
        prev = False
        for r in truth:
            cur = bool(r.get("collision_stalled"))
            stalls += int(cur and not prev)
            prev = cur
        m["collision_stall_events"] = stalls
        m["opponent_min_distance_m"] = min(math.hypot(r["robot"][0] - r["opponent"][0], r["robot"][1] - r["opponent"][1]) for r in truth)
    grasp = [r for r in log if r["kind"] == "grasp_result"]
    m["grasp_success"] = any(r["success"] for r in grasp)
    m["grasp_attempts"] = len(grasp)
    trans = [r for r in log if r["kind"] == "transition"]
    m["states"] = [[r["t"], r["state"], r.get("reason", "")] for r in trans]
    done = next((r["t"] for r in trans if r["state"] == "SAFE_STOP"), None)
    m["completion_time_s"] = done
    m["first_failure"] = summary.get("strategy", {}).get("first_failure")
    m["timing"] = summary.get("timing")
    m["obstacle_holds"] = summary.get("strategy", {}).get("obstacle_holds")
    m["success"] = bool(m.get("placement_success") and m.get("arrival", {}).get("fully_inside") and m["grasp_success"])
    m["classification"] = classify(m)
    if truth:
        from .scoring import score_final
        m["score"] = score_final(truth[-1])
    return m


def placements_estimate(log):
    rel = [r for r in log if r["kind"] == "release"]
    return rel[-1] if rel else None


def classify(m):
    if m.get("success"):
        return "success"
    f = m.get("first_failure") or {}
    if f:
        return f"{f.get('kind')}_failure_in_{f.get('state')}"
    if not m.get("grasp_success"):
        return "no_grasp"
    if not m.get("placement_success"):
        return "placement_miss"
    if not m.get("arrival", {}).get("fully_inside"):
        return "arrival_miss"
    return "unknown"
