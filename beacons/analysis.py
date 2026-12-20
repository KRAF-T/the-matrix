"""Offline evaluation of one run (evaluation only: reads the ground truth recorded by the probe).

    python -m beacons.analysis runs/<run>          # prints and writes runs/<run>/beacon_metrics.json

* beacon measurement error: each own-robot observation against the true pose at its acquisition time;
* observation age at fusion (match clock) and network delay (wall clock);
* fix usage (accepted / gated / stale / relocalized), longest interval without an accepted fix;
* throughput: observation link vs raw video the robot would otherwise receive;
* estimator pose error and score (from ``metrics.json``).
"""
from __future__ import annotations

import bisect
import json
import math
import sys
from pathlib import Path


def _q(values, f):
    v = sorted(values)
    return None if not v else v[min(len(v) - 1, int(f * len(v)))]


def _stats(values, scale=1.0, nd=1):
    if not values:
        return None
    r = lambda x: None if x is None else round(x * scale, nd)
    return {"n": len(values), "mean": r(sum(values) / len(values)), "p50": r(_q(values, 0.5)),
            "p95": r(_q(values, 0.95)), "max": r(max(values))}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_truth(run: Path):
    path = run / "evaluation" / "ground_truth.jsonl"
    ts, poses = [], []
    if path.exists():
        for line in path.open():
            d = json.loads(line)
            if d.get("robot"):
                ts.append(d["t"])
                poses.append(d["robot"])
    return ts, poses


def truth_at(ts, poses, t):
    if not ts or t < ts[0] or t > ts[-1]:
        return None
    i = bisect.bisect_left(ts, t)
    if i == 0:
        return poses[0]
    t0, t1 = ts[i - 1], ts[i]
    a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    p0, p1 = poses[i - 1], poses[i]
    return [p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]), p0[2] + a * _wrap(p1[2] - p0[2])]


def analyse(run: Path):
    run = Path(run)
    team = "yellow"
    cfg = json.loads((run / "run_config.json").read_text()) if (run / "run_config.json").exists() else {}
    mode = (cfg.get("distributed_perception") or {}).get("mode", "none")
    sign = 1.0 if team == "yellow" else -1.0
    ts, poses = load_truth(run)
    obs, batches, relocs = [], [], 0
    releases, safe_stop = [], None
    est, clock = [], []
    for line in (run / "controller.jsonl").open():
        d = json.loads(line)
        k = d.get("kind")
        if k == "beacon_obs":
            obs.append(d)
        elif k == "beacon_batch":
            batches.append(d)
        elif k == "beacon_relocalize":
            relocs += 1
        elif k == "release":
            releases.append(round(d["t"], 1))
        elif k == "transition" and d.get("state") == "SAFE_STOP":
            safe_stop = (round(d["t"], 1), d.get("reason"))
        elif k == "loop":
            est.append((d["t"], d["x"], d["y"], d["yaw"]))
        elif k == "estimate" and "match_t" in d:
            clock.append((d.get("wall"), d["match_t"]))      # absolute monotonic wall time, logged by JsonlLog
    # Match time when an observation was fused, from the controller's wall clock: the loop events give
    # (wall, match time) pairs every 50 ms; interpolating removes the one-tick staleness of the controller's
    # own match_time (age = fused instant - acquisition instant, both in match time).
    cw = [(w, t) for w, t in clock if w is not None]
    walls = [w for w, _ in cw]

    def match_time_at(wall):
        if not cw or wall is None:
            return None
        i = bisect.bisect_left(walls, wall)
        if i == 0 or i >= len(cw):
            return None
        (w0, t0), (w1, t1) = cw[i - 1], cw[i]
        return t0 + (t1 - t0) * (wall - w0) / max(w1 - w0, 1e-9)

    per_beacon = {}
    for o in obs:
        b = per_beacon.setdefault(o["beacon"], {"err": [], "dx": [], "dy": [], "yaw": [], "reasons": {}, "age": []})
        b["reasons"][o["reason"]] = b["reasons"].get(o["reason"], 0) + 1
        if "x" not in o:
            continue
        fused = match_time_at(o.get("wall"))
        b["age"].append(fused - o["t_acq"] if fused is not None else o["age"])
        tr = truth_at(ts, poses, o["t_acq"])
        if tr is None:
            continue
        dx, dy = sign * o["x"] - tr[0], sign * o["y"] - tr[1]
        b["err"].append(math.hypot(dx, dy))
        b["dx"].append(dx)
        b["dy"].append(dy)
        if o.get("yaw") is not None:
            b["yaw"].append(abs(_wrap(o["yaw"] + (0 if team == "yellow" else math.pi) - tr[2])))
    beacons = {}
    for name, b in per_beacon.items():
        beacons[name] = {"reasons": b["reasons"], "error_mm": _stats(b["err"], 1000),
                         "bias_mm": [round(1000 * sum(b["dx"]) / len(b["dx"]), 1), round(1000 * sum(b["dy"]) / len(b["dy"]), 1)] if b["dx"] else None,
                         "yaw_error_deg": _stats(b["yaw"], 180 / math.pi, 2), "age_ms": _stats(b["age"], 1000)}
    used_t = sorted(o["t"] for o in obs if o.get("used"))
    gaps = [b - a for a, b in zip(used_t, used_t[1:])]
    # estimator error from the controller's own loop log (dense) against ground truth
    pos_err, yaw_err = [], []
    for t, x, y, yaw in est:
        tr = truth_at(ts, poses, t)
        if tr is None:
            continue
        pos_err.append(math.hypot(sign * x - tr[0], sign * y - tr[1]))
        yaw_err.append(abs(_wrap(yaw + (0 if team == "yellow" else math.pi) - tr[2])))
    summary = json.loads((run / "summary.json").read_text()) if (run / "summary.json").exists() else {}
    metrics = json.loads((run / "metrics.json").read_text()) if (run / "metrics.json").exists() else {}
    dp = summary.get("distributed_perception") or {}
    duration = max((d[0] for d in est), default=0.0) or 1.0
    nodes = dp.get("nodes") or {}
    video_bytes = sum((n or {}).get("camera_bytes", 0) for n in nodes.values())
    obs_bytes = sum(b.get("bytes") or 0 for b in batches)
    timing = summary.get("timing", {})
    loop = (summary.get("loop") or {})
    out = {
        "run": run.name, "mode": mode,
        "classification": metrics.get("classification"), "score": (metrics.get("score") or {}).get("total"),
        "pose_error_mm": _stats(pos_err, 1000), "yaw_error_deg": _stats(yaw_err, 180 / math.pi, 2),
        "metrics_position_error_mm": {k: round(1000 * v, 1) for k, v in (metrics.get("position_error_m") or {}).items() if isinstance(v, (int, float))},
        "beacons": beacons,
        "fixes": {"used": len(used_t), "relocalizations": relocs, "longest_gap_s": round(max(gaps), 2) if gaps else None,
                  "first_s": used_t[0] if used_t else None},
        "network": {"net_delay_ms": _stats([b["net_ms"] for b in batches if b.get("net_ms") is not None]),
                    "batches": len(batches), "observation_kbps": round(8 * obs_bytes / duration / 1000, 1),
                    "receiver": dp.get("receiver"), "emulator": {k: v for k, v in (dp.get("network") or {}).items() if k != "config"}},
        "video_equivalent_kbps": round(8 * video_bytes / duration / 1000, 1) if video_bytes else None,
        "beacon_processing_ms": {k: (v or {}).get("processing_ms") for k, v in nodes.items()},
        "controller": {"tick_mean_ms": round((timing.get("tick") or {}).get("mean_ms", 0), 2),
                       "tick_max_ms": round((timing.get("tick") or {}).get("max_ms", 0), 1),
                       "beacon_inline_mean_ms": round((timing.get("beacon_inline") or {}).get("mean_ms", 0), 2) if timing.get("beacon_inline") else None,
                       "loop_wall_ms": (loop.get("loop_wall_ms") if isinstance(loop, dict) else None)},
        "first_failure": (metrics.get("first_failure") or {}).get("detail"),
        "releases_s": releases, "safe_stop": safe_stop,
    }
    (run / "beacon_metrics.json").write_text(json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    for path in sys.argv[1:]:
        print(json.dumps(analyse(Path(path)), indent=1))
