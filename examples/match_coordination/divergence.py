"""Where do two runs of the same case (same seed) part ways?  ``python -m examples.match_coordination.divergence DIR_A DIR_B``

Each DIR is a case directory (``runs/x/coord_stack__idle__s11``).  The script prints the timing indicators of the main robot's
control loop, the delay between the two runs at every state transition, and the distance between the two estimated
trajectories over time.  The simulator runs in real time beside the controllers (no lock-step), so the number of control
iterations per second of match, and the latency of each, depend on scheduling: that is what makes the first
millimetres differ, and the closed loop (alignment convergence, grasp timing) then amplifies it.
"""
from __future__ import annotations

import bisect
import json
import sys
from pathlib import Path

from .matrix import jsonl, timing


def compare(a_dir, b_dir, step=50):
    a, b = jsonl(Path(a_dir) / "yellow.jsonl"), jsonl(Path(b_dir) / "yellow.jsonl")
    out = {"timing": [timing(a), timing(b)], "transitions": [], "distance_mm": []}
    ta = [r for r in a if r.get("kind") == "transition"]
    tb = [r for r in b if r.get("kind") == "transition"]
    for x, y in zip(ta, tb):
        out["transitions"].append({"state": x["state"], "t_a": round(x["t"], 2), "t_b": round(y["t"], 2),
                                   "delay_s": round(y["t"] - x["t"], 2), "same_state": x["state"] == y["state"]})
    ea = [r for r in a if r.get("kind") == "estimate"]
    eb = [r for r in b if r.get("kind") == "estimate"]
    times = [r["t"] for r in eb]
    for e in ea[::step]:
        i = bisect.bisect_left(times, e["t"])
        if i < len(eb):
            out["distance_mm"].append((round(e["t"], 1), round(1000 * ((e["x"] - eb[i]["x"]) ** 2 + (e["y"] - eb[i]["y"]) ** 2) ** 0.5, 1)))
    first = next((t for t, d in out["distance_mm"] if d > 5.0), None)
    out["first_5mm_divergence_s"] = first
    return out


if __name__ == "__main__":
    print(json.dumps(compare(sys.argv[1], sys.argv[2]), indent=1))
